//! The aCute mirrors on the parallel path (issue #90 ticket (d); ADR
//! 0005 section 7, the per-worker scratch): the mechanical transform
//! of the acute-feature bodies - findNewSPLocation and its two
//! variants, the smoothing walk, the neighbor walk and the minimum
//! distance - into ParCtx methods over the worker-local AcutePool.
//! The pure geometry helpers stay the serial calls (the PhaseBehavior
//! lend reconstructs their `&Behavior`).

use std::f64::consts::PI;

use crate::acute::geometry::{
    choose_correct_point, circle_line_intersection, line_line_intersection, point_between_points,
    polygon_angles, test_triangle_angle,
};
use crate::acute::pool::AcutePool;
use crate::acute::steiner::longest_shortest_edge;
use crate::acute::wedge::{
    get_wedge_intersection_with_max_angle, get_wedge_intersection_without_max_angle,
};
use crate::algorithm::locate::LocateResult;
use crate::mesh::handles::{Otri, DUMMY_TRI, NULL_ROW};
use crate::mesh::slots::FREE_VERTEX;

use super::engine::{MirFail, ParCtx, PhaseBehavior};

use crate::acute::COMP_CONST;

impl<'w, 'a> ParCtx<'w, 'a> {
    // ---------------------------------------------------------------------

    /// C: findNewSPLocation (acute.c:95-105; banner at acute.c:87-93:
    /// "Steiner point insertion routine / findNewSPLocation() Find a new
    /// location for a Steiner point"). The -U dispatcher: with no maximum
    /// angle set (b->maxangle == 0.00000) the pick is the Without
    /// variant, otherwise the With variant (acute.c:98-103).
    ///
    /// C's own offcenter parameter is never read - both calls pass the
    /// literal 1 (acute.c:100, 102) - so the port keeps the parameter
    /// unread and passes true, C's exact behavior for every caller
    /// (triangle.c:7437 passes 1); the interpolants return as a tuple
    /// where C writes through its REAL pointers (D26).
    #[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:95)
    #[allow(unused_variables)]
    // C-parity: C's offcenter parameter is
    // never read (acute.c:95-103); the literal 1 of acute.c:100, 102 is
    // passed instead
    #[allow(clippy::too_many_arguments)] // C-parity: the ten-parameter C
    // signature (acute.c:95-97)
    #[allow(clippy::float_cmp)] // C-parity: b->maxangle == 0.00000 verbatim
                                // (acute.c:99)
    pub(crate) fn find_new_sp_location(
        &mut self,
        b: &PhaseBehavior,
        torg: u32,
        tdest: u32,
        tapex: u32,
        circumcenter: u32,
        offcenter: bool,
        badotri: Otri,
    ) -> Result<(f64, f64), MirFail> {
        // Based on using -U switch, call the corresponding function
        // (acute.c:98)
        if b.maxangle == 0.00000 {
            self.find_new_sp_location_without_max_angle(
                b,
                torg,
                tdest,
                tapex,
                circumcenter,
                true,
                badotri,
            )
        } else {
            self.find_new_sp_location_with_max_angle(
                b,
                torg,
                tdest,
                tapex,
                circumcenter,
                true,
                badotri,
            )
        }
    } // end of findNewSPLocation() (acute.c:105)

    // ---------------------------------------------------------------------

    /// C: findNewSPLocationWithoutMaxAngle (acute.c:113-714; banner at
    /// acute.c:107-112). The Steiner-point pick with no -U bound: the
    /// circumcenter, Ungor's off-center for the REALLY BAD triangle, and
    /// for the ALMOST GOOD triangle the aCute machinery - local smoothing
    /// (doSmoothing, the relocated vertex deleted in place, acute.c:407,
    /// 412, 417) or else the petal construction with its two-direction
    /// Voronoi walk (the first direction along the shortest edge, the
    /// second along the middle edge), every suggestion guarded by
    /// testTriangleAngle and closed by the lengthConst sanity check.
    ///
    /// The circumcenter row is written through the vx_set_real chokepoint
    /// exactly where C stores through its vertex pointer (acute.c:704-
    /// 708); the xi/eta interpolants return as a tuple where C writes
    /// through its REAL pointers (acute.c:711-712), the tri_findcircumcenter
    /// precedent, and deletevertex's allocation routes through the D8
    /// funnel, so the C void becomes a Result (D26). The dead stores C
    /// keeps in its orientation switch - xMiddleEdge/yMiddleEdge/
    /// xLongestEdge/yLongestEdge (acute.c:237-238 and the five further
    /// arms) are never read - are dropped per the D19/D24 dead-store rule
    /// (D27); everything else is statement-identical.
    #[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:113)
    #[allow(clippy::too_many_arguments)] // C-parity: the ten-parameter C
    // signature (acute.c:113-115)
    #[allow(clippy::needless_late_init)]
    // C-parity: Hale's declaration
    // block (acute.c:117-178) keeps C's declaration-then-assignment shape
    #[allow(clippy::assign_op_pattern)] // C-parity: the vector, ax/ay
                                        // and inter accumulation stores keep C's x = x + y and x = x / y
                                        // shapes verbatim (acute.c:472-473, 527-531, 584-585, 643-647)
    pub(crate) fn find_new_sp_location_without_max_angle(
        &mut self,
        b: &PhaseBehavior,
        torg: u32,
        tdest: u32,
        tapex: u32,
        circumcenter: u32,
        offcenter: bool,
        badotri: Otri,
    ) -> Result<(f64, f64), MirFail> {
        // for calculating the distances of the edges (acute.c:117-119)
        let xdo: f64;
        let ydo: f64;
        let xao: f64;
        let yao: f64;
        let xda: f64;
        let yda: f64;
        let dodist: f64;
        let aodist: f64;
        let dadist: f64;
        // for exact calculation (acute.c:120-122)
        let denominator: f64;
        let mut dx: f64;
        let mut dy: f64;
        let dxoff: f64;
        let dyoff: f64;

        // keeps the difference of coordinates edge (acute.c:125-126). The
        // xMiddleEdge/yMiddleEdge/xLongestEdge/yLongestEdge stores of C's
        // switch (acute.c:237-238 and the five further arms) are dead in C
        // (never read anywhere) and are dropped (D27, the D19/D24
        // dead-store rule).
        let xShortestEdge: f64;
        let yShortestEdge: f64;
        // keeps the square of edge lengths (acute.c:128-129)
        let shortestEdgeDist: f64;
        let middleEdgeDist: f64;
        let longestEdgeDist: f64;
        // keeps the vertices according to the angle incident to that
        // vertex in a triangle (acute.c:131-132); the NULL handles mirror
        // C's NULL vertex pointers, and the orientation switch below
        // assigns all three before any read.
        let smallestAngleCorner: u32;
        let middleAngleCorner: u32;
        let largestAngleCorner: u32;
        // keeps the type of orientation of the triangle (acute.c:134-135)
        let orientation: i32;
        // keeps the coordinates of circumcenter of itself and neighbor
        // triangle circumcenter (acute.c:136-137); zero-init (D27, the D24
        // pin class): the found-direction findcircumcenter writes
        // neighborCircumcenter before any read.
        let mut myCircumcenter = [0.0f64; 2];
        let mut neighborCircumcenter = [0.0f64; 2];
        // keeps if bad triangle is almost good or not (acute.c:139-140)
        let mut almostGood = 0;
        // keeps the cosine of the largest angle (acute.c:141-142)
        let cosMaxAngle: f64;
        let isObtuse: i32; // 1: obtuse 0: nonobtuse (acute.c:143)
                           // keeps the radius of petal (acute.c:144-145)
        let petalRadius: f64;
        // for calculating petal center (acute.c:146-148)
        let xPetalCtr_1: f64;
        let yPetalCtr_1: f64;
        let xPetalCtr_2: f64;
        let yPetalCtr_2: f64;
        let xPetalCtr: f64;
        let yPetalCtr: f64;
        let xMidOfShortestEdge: f64;
        let yMidOfShortestEdge: f64;
        let dxcenter1: f64;
        let dycenter1: f64;
        let dxcenter2: f64;
        let dycenter2: f64;
        // for finding neighbor (acute.c:149-151); zero-init (D27, the D24
        // pin class): getNeighborsVertex writes the neighbor handle on
        // every path (acute.c:2238).
        let mut neighborotri = Otri {
            tri: DUMMY_TRI,
            orient: 0,
        };
        let mut thirdPoint = [0.0f64; 2];
        let mut neighborNotFound: i32;
        // for keeping the vertices of the neighbor triangle (acute.c:153-
        // 156); the NULL initializers are dead stores (every read sits
        // inside the found branch that assigned them first, acute.c:463-
        // 465) and drop per D27.
        let mut neighborvertex_1: u32;
        let mut neighborvertex_2: u32;
        let mut neighborvertex_3: u32;
        // dummy variables (acute.c:157-158): C's xi_tmp/eta_tmp catch the
        // neighbor findcircumcenter's interpolant writes that no one ever
        // reads; the ignored tuple elements below are their mirror.
        // for petal intersection (acute.c:159-161); zero-init (D27, the
        // D24 pin class): the found directions write p and voronoiOrInter
        // through their intersections before any read.
        let mut vector_x: f64;
        let mut vector_y: f64;
        let xMidOfLongestEdge: f64;
        let yMidOfLongestEdge: f64;
        let mut inter_x: f64;
        let mut inter_y: f64;
        let mut p = [0.0f64; 5];
        let mut voronoiOrInter = [0.0f64; 4];
        let mut isCorrect: i32;
        // for vector calculations in perturbation (acute.c:163-164)
        let mut ax: f64;
        let mut ay: f64;
        let mut d: f64;
        let pertConst = 0.06; // perturbation constant (acute.c:165)
        let lengthConst = 1.0; // used at comparing circumcenter's distance
                               // to proposed point's distance (acute.c:167)
        let justAcute = 1.0; // used for making the program working for one
                             // direction only (acute.c:168)
                             // for smoothing (acute.c:169-171); zero-init (D27, the D24 pin
                             // class): the relocated branch writes newloc through doSmoothing
                             // before the reads.
        let mut relocated = 0; // used to differentiate between calling
                               // the deletevertex and just proposing a steiner point (acute.c:170)
        let mut newloc = [0.0f64; 2]; // new location suggested by smoothing
                                      // zero-init (D27): C leaves both indeterminate (acute.c:172); the
                                      // only read (acute.c:707-708) sits behind relocated > 0, which
                                      // re-stores both first (acute.c:402-403).
        let mut origin_x: f64 = 0.0; // for keeping torg safe (acute.c:172)
        let mut origin_y: f64 = 0.0;
        let mut delotri: Otri; // keeping the original orientation for
                               // relocation process (acute.c:173)
                               // keeps the first and second direction suggested points
                               // (acute.c:174-175)
        let mut dxFirstSuggestion: f64;
        let mut dyFirstSuggestion: f64;
        let mut dxSecondSuggestion: f64;
        let mut dySecondSuggestion: f64;
        // second direction variables (acute.c:176-177)
        let xMidOfMiddleEdge: f64;
        let yMidOfMiddleEdge: f64;
        // END OF HALE'S VARIABLES (acute.c:178)

        // C: m->circumcentercount++; (acute.c:180)
        self.tallies.circumcentercount += 1;

        /* Compute the circumcenter of the triangle. */
        // C: xdo = tdest[0] - torg[0]; ... yda = tapex[1] - tdest[1];
        // (acute.c:183-188)
        xdo = self.vx_x(tdest) - self.vx_x(torg);
        ydo = self.vx_y(tdest) - self.vx_y(torg);
        xao = self.vx_x(tapex) - self.vx_x(torg);
        yao = self.vx_y(tapex) - self.vx_y(torg);
        xda = self.vx_x(tapex) - self.vx_x(tdest);
        yda = self.vx_y(tapex) - self.vx_y(tdest);
        // keeps the square of the distances (acute.c:189-193)
        dodist = xdo * xdo + ydo * ydo;
        aodist = xao * xao + yao * yao;
        dadist = (self.vx_x(tdest) - self.vx_x(tapex)) * (self.vx_x(tdest) - self.vx_x(tapex))
            + (self.vx_y(tdest) - self.vx_y(tapex)) * (self.vx_y(tdest) - self.vx_y(tapex));
        // checking if the user wanted exact arithmetic or not (acute.c:194)
        if b.noexact {
            denominator = 0.5 / (xdo * yao - xao * ydo);
        } else {
            /* Use the counterclockwise() routine to ensure a positive (and */
            /*   reasonably accurate) result, avoiding any possibility of   */
            /*   division by zero.                                          */
            denominator = 0.5
                / self.counterclockwise(
                    b,
                    self.vertex_coords(tdest),
                    self.vertex_coords(tapex),
                    self.vertex_coords(torg),
                );
            /* Don't count the above as an orientation test. */
            self.tallies.counterclockcount -= 1;
        }
        // calculate the circumcenter in terms of distance to origin point
        // (acute.c:205-207)
        dx = (yao * dodist - ydo * aodist) * denominator;
        dy = (xdo * aodist - xao * dodist) * denominator;
        // for debugging and for keeping circumcenter to use later:
        // coordinate value of the circumcenter (acute.c:208-211)
        myCircumcenter[0] = self.vx_x(torg) + dx;
        myCircumcenter[1] = self.vx_y(torg) + dy;

        delotri = badotri; // save for later (acute.c:213)
                           /////////////////// FINDING THE ORIENTATION OF TRIANGLE //////////////////
                           // The shortest-edge comment block (acute.c:215-219) and the
                           // orientation table (acute.c:223-230) are quoted on
                           // longestShortestEdge.
                           // find the orientation of the triangle, basically shortest and
                           // longest edges (acute.c:221)
        orientation = longest_shortest_edge(aodist, dadist, dodist);
        match orientation {
            123 => {
                // assign necessary information (acute.c:233)
                // smallest angle corner: dest (acute.c:234)
                // largest angle corner: apex (acute.c:235)
                xShortestEdge = xao;
                yShortestEdge = yao;
                shortestEdgeDist = aodist;
                middleEdgeDist = dadist;
                longestEdgeDist = dodist;
                smallestAngleCorner = tdest;
                middleAngleCorner = torg;
                largestAngleCorner = tapex;
            }
            132 => {
                // assign necessary information (acute.c:249)
                // smallest angle corner: dest (acute.c:250)
                // largest angle corner: org (acute.c:251)
                xShortestEdge = xao;
                yShortestEdge = yao;
                shortestEdgeDist = aodist;
                middleEdgeDist = dodist;
                longestEdgeDist = dadist;
                smallestAngleCorner = tdest;
                middleAngleCorner = tapex;
                largestAngleCorner = torg;
            }
            213 => {
                // assign necessary information (acute.c:265)
                // smallest angle corner: org (acute.c:266)
                // largest angle corner: apex (acute.c:267)
                xShortestEdge = xda;
                yShortestEdge = yda;
                shortestEdgeDist = dadist;
                middleEdgeDist = aodist;
                longestEdgeDist = dodist;
                smallestAngleCorner = torg;
                middleAngleCorner = tdest;
                largestAngleCorner = tapex;
            }
            231 => {
                // assign necessary information (acute.c:280)
                // smallest angle corner: org (acute.c:281)
                // largest angle corner: dest (acute.c:282)
                xShortestEdge = xda;
                yShortestEdge = yda;
                shortestEdgeDist = dadist;
                middleEdgeDist = dodist;
                longestEdgeDist = aodist;
                smallestAngleCorner = torg;
                middleAngleCorner = tapex;
                largestAngleCorner = tdest;
            }
            312 => {
                // assign necessary information (acute.c:295)
                // smallest angle corner: apex (acute.c:296)
                // largest angle corner: org (acute.c:297)
                xShortestEdge = xdo;
                yShortestEdge = ydo;
                shortestEdgeDist = dodist;
                middleEdgeDist = aodist;
                longestEdgeDist = dadist;
                smallestAngleCorner = tapex;
                middleAngleCorner = tdest;
                largestAngleCorner = torg;
            }
            321 => {
                // assign necessary information (acute.c:310)
                // smallest angle corner: apex (acute.c:311)
                // largest angle corner: dest (acute.c:312)
                xShortestEdge = xdo;
                yShortestEdge = ydo;
                shortestEdgeDist = dodist;
                middleEdgeDist = dadist;
                longestEdgeDist = aodist;
                smallestAngleCorner = tapex;
                middleAngleCorner = torg;
                largestAngleCorner = tdest;
            }
            // C's switch has no default arm (acute.c:232-326); the six
            // codes are exhaustive over longestShortestEdge's returns
            // (acute.c:1847).
            _ => unreachable!("orientation is one of the six codes (acute.c:232)"),
        } // end of switch (acute.c:326)
          // check for offcenter condition (acute.c:327-328)
        if offcenter && b.offconstant > 0.0 {
            // origin has the smallest angle (acute.c:329-330)
            if orientation == 213 || orientation == 231 {
                /* Find the position of the off-center, as described by Alper Ungor. */
                dxoff = 0.5 * xShortestEdge - b.offconstant * yShortestEdge;
                dyoff = 0.5 * yShortestEdge + b.offconstant * xShortestEdge;
                /* If the off-center is closer to destination than the */
                /*   circumcenter, use the off-center instead.        */
                // REALLY BAD CASE (acute.c:336-341)
                if dxoff * dxoff + dyoff * dyoff < (dx - xdo) * (dx - xdo) + (dy - ydo) * (dy - ydo)
                {
                    dx = xdo + dxoff;
                    dy = ydo + dyoff;
                }
                // ALMOST GOOD CASE (acute.c:342-345)
                else {
                    almostGood = 1;
                }
            }
            // destination has the smallest angle (acute.c:346-347)
            else if orientation == 123 || orientation == 132 {
                /* Find the position of the off-center, as described by Alper Ungor. */
                dxoff = 0.5 * xShortestEdge + b.offconstant * yShortestEdge;
                dyoff = 0.5 * yShortestEdge - b.offconstant * xShortestEdge;
                /* If the off-center is closer to the origin than the */
                /*   circumcenter, use the off-center instead.        */
                // REALLY BAD CASE (acute.c:353-357)
                if dxoff * dxoff + dyoff * dyoff < dx * dx + dy * dy {
                    dx = dxoff;
                    dy = dyoff;
                }
                // ALMOST GOOD CASE (acute.c:358-361)
                else {
                    almostGood = 1;
                }
            }
            // apex has the smallest angle: orientation == 312 || 321
            // (acute.c:362-363)
            else {
                /* Find the position of the off-center, as described by Alper Ungor. */
                dxoff = 0.5 * xShortestEdge - b.offconstant * yShortestEdge;
                dyoff = 0.5 * yShortestEdge + b.offconstant * xShortestEdge;
                /* If the off-center is closer to the origin than the */
                /*   circumcenter, use the off-center instead.        */
                // REALLY BAD CASE (acute.c:369-373)
                if dxoff * dxoff + dyoff * dyoff < dx * dx + dy * dy {
                    dx = dxoff;
                    dy = dyoff;
                }
                // ALMOST GOOD CASE (acute.c:374-377)
                else {
                    almostGood = 1;
                }
            }
        }
        // if the bad triangle is almost good, apply our approach
        // (acute.c:380-381)
        if almostGood == 1 {
            // calculate cosine of largest angle (acute.c:383-384)
            cosMaxAngle = (middleEdgeDist + shortestEdgeDist - longestEdgeDist)
                / (2.0 * middleEdgeDist.sqrt() * shortestEdgeDist.sqrt());
            if cosMaxAngle < 0.0 {
                // obtuse (acute.c:385-387)
                isObtuse = 1;
            } else if (cosMaxAngle - 0.0).abs() <= COMP_CONST {
                // right triangle (largest angle is 90 degrees)
                // (acute.c:388-390)
                isObtuse = 1;
            } else {
                // nonobtuse (acute.c:391-393)
                isObtuse = 0;
            }
            // RELOCATION (LOCAL SMOOTHING): check for possible relocation
            // of one of triangle's points (acute.c:395-397)
            relocated = self.do_smoothing(b, delotri, torg, tdest, tapex, &mut newloc);
            // if relocation is possible, delete that vertex and insert a
            // vertex at the new location (acute.c:398-399)
            if relocated > 0 {
                dx = newloc[0] - self.vx_x(torg);
                dy = newloc[1] - self.vx_y(torg);
                origin_x = self.vx_x(torg); // keep for later use
                origin_y = self.vx_y(torg); // (acute.c:402-403)
                match relocated {
                    1 => {
                        // C: deletevertex(m,b,&delotri); (acute.c:407)
                        self.delete_vertex(b, &mut delotri)?;
                    }
                    2 => {
                        // C: lnextself(delotri); deletevertex(m,b,&delotri);
                        // (acute.c:411-412)
                        delotri.lnext_self();
                        self.delete_vertex(b, &mut delotri)?;
                    }
                    3 => {
                        // C: lprevself(delotri); deletevertex(m,b,&delotri);
                        // (acute.c:416-417)
                        delotri.lprev_self();
                        self.delete_vertex(b, &mut delotri)?;
                    }
                    // C's switch has no default arm (acute.c:404-420);
                    // doSmoothing returns 0 or the flag values 1, 2, 3
                    // (acute.c:2034).
                    _ => {}
                }
            } else {
                // calculate radius of the petal according to angle
                // constraint: first find the visible region, PETAL; find
                // the center of the circle and radius (acute.c:422-425)
                petalRadius = shortestEdgeDist.sqrt() / (2.0 * (b.minangle * PI / 180.0).sin());
                // compute two possible centers of the petal: finding the
                // center, first find the middle point of smallest edge
                // (acute.c:426-430)
                xMidOfShortestEdge =
                    (self.vx_x(middleAngleCorner) + self.vx_x(largestAngleCorner)) / 2.0;
                yMidOfShortestEdge =
                    (self.vx_y(middleAngleCorner) + self.vx_y(largestAngleCorner)) / 2.0;
                // two possible centers (acute.c:431-440)
                xPetalCtr_1 = xMidOfShortestEdge
                    + (petalRadius * petalRadius - (shortestEdgeDist / 4.0)).sqrt()
                        * (self.vx_y(middleAngleCorner) - self.vx_y(largestAngleCorner))
                        / shortestEdgeDist.sqrt();
                yPetalCtr_1 = yMidOfShortestEdge
                    + (petalRadius * petalRadius - (shortestEdgeDist / 4.0)).sqrt()
                        * (self.vx_x(largestAngleCorner) - self.vx_x(middleAngleCorner))
                        / shortestEdgeDist.sqrt();
                xPetalCtr_2 = xMidOfShortestEdge
                    - (petalRadius * petalRadius - (shortestEdgeDist / 4.0)).sqrt()
                        * (self.vx_y(middleAngleCorner) - self.vx_y(largestAngleCorner))
                        / shortestEdgeDist.sqrt();
                yPetalCtr_2 = yMidOfShortestEdge
                    - (petalRadius * petalRadius - (shortestEdgeDist / 4.0)).sqrt()
                        * (self.vx_x(largestAngleCorner) - self.vx_x(middleAngleCorner))
                        / shortestEdgeDist.sqrt();
                // find the correct circle since there will be two possible
                // circles: calculate the distance to smallest angle corner
                // (acute.c:441-446)
                dxcenter1 = (xPetalCtr_1 - self.vx_x(smallestAngleCorner))
                    * (xPetalCtr_1 - self.vx_x(smallestAngleCorner));
                dycenter1 = (yPetalCtr_1 - self.vx_y(smallestAngleCorner))
                    * (yPetalCtr_1 - self.vx_y(smallestAngleCorner));
                dxcenter2 = (xPetalCtr_2 - self.vx_x(smallestAngleCorner))
                    * (xPetalCtr_2 - self.vx_x(smallestAngleCorner));
                dycenter2 = (yPetalCtr_2 - self.vx_y(smallestAngleCorner))
                    * (yPetalCtr_2 - self.vx_y(smallestAngleCorner));

                // whichever is closer to smallest angle corner, it must be
                // the center (acute.c:448-453)
                if dxcenter1 + dycenter1 <= dxcenter2 + dycenter2 {
                    xPetalCtr = xPetalCtr_1;
                    yPetalCtr = yPetalCtr_1;
                } else {
                    xPetalCtr = xPetalCtr_2;
                    yPetalCtr = yPetalCtr_2;
                }

                // find the third point of the neighbor triangle
                // (acute.c:455-457)
                neighborNotFound = self.get_neighbors_vertex(
                    badotri,
                    self.vx_x(middleAngleCorner),
                    self.vx_y(middleAngleCorner),
                    self.vx_x(smallestAngleCorner),
                    self.vx_y(smallestAngleCorner),
                    &mut thirdPoint,
                    &mut neighborotri,
                );
                // find the circumcenter of the neighbor triangle: if we
                // cannot find any appropriate suggestion, we use
                // circumcenter (acute.c:458-460)
                dxFirstSuggestion = dx;
                dyFirstSuggestion = dy;
                // if there is a neighbor triangle (acute.c:461-462)
                if neighborNotFound == 0 {
                    neighborvertex_1 = self.org(neighborotri);
                    neighborvertex_2 = self.dest(neighborotri);
                    neighborvertex_3 = self.apex(neighborotri);
                    // now calculate neighbor's circumcenter which is the
                    // voronoi site (acute.c:466-467); C's dummy xi_tmp/
                    // eta_tmp out-pointers are the ignored tuple elements
                    let (nc_x, nc_y, _xi_tmp, _eta_tmp) = self.find_circumcenter(
                        b,
                        self.vertex_coords(neighborvertex_1),
                        self.vertex_coords(neighborvertex_2),
                        self.vertex_coords(neighborvertex_3),
                        false,
                    );
                    neighborCircumcenter[0] = nc_x;
                    neighborCircumcenter[1] = nc_y;
                    // compute petal and Voronoi edge intersection: in
                    // order to avoid degenerate cases, we need to do a
                    // vector based calculation for line (acute.c:468-473)
                    vector_x = self.vx_y(middleAngleCorner) - self.vx_y(smallestAngleCorner); // (-y, x)
                    vector_y = self.vx_x(smallestAngleCorner) - self.vx_x(middleAngleCorner);
                    vector_x = myCircumcenter[0] + vector_x;
                    vector_y = myCircumcenter[1] + vector_y;

                    // by intersecting bisectors you will end up with the
                    // one you want to walk on; then this line and circle
                    // should be intersected (acute.c:476-479)
                    circle_line_intersection(
                        myCircumcenter[0],
                        myCircumcenter[1],
                        vector_x,
                        vector_y,
                        xPetalCtr,
                        yPetalCtr,
                        petalRadius,
                        &mut p,
                    );
                    // choose the correct intersection point: calculate
                    // middle point of the longest edge(bisector)
                    // (acute.c:480-483)
                    xMidOfLongestEdge =
                        (self.vx_x(middleAngleCorner) + self.vx_x(smallestAngleCorner)) / 2.0;
                    yMidOfLongestEdge =
                        (self.vx_y(middleAngleCorner) + self.vx_y(smallestAngleCorner)) / 2.0;
                    // we need to find correct intersection point, since
                    // line intersects circle twice (acute.c:484-486)
                    isCorrect = choose_correct_point(
                        xMidOfLongestEdge,
                        yMidOfLongestEdge,
                        p[3],
                        p[4],
                        myCircumcenter[0],
                        myCircumcenter[1],
                        isObtuse,
                    );
                    // make sure which point is the correct one to be
                    // considered (acute.c:487-494)
                    if isCorrect == 1 {
                        inter_x = p[3];
                        inter_y = p[4];
                    } else {
                        inter_x = p[1];
                        inter_y = p[2];
                    }
                    // check if there is a Voronoi vertex between before
                    // intersection: check if the voronoi vertex is between
                    // the intersection and circumcenter (acute.c:495-498)
                    point_between_points(
                        inter_x,
                        inter_y,
                        myCircumcenter[0],
                        myCircumcenter[1],
                        neighborCircumcenter[0],
                        neighborCircumcenter[1],
                        &mut voronoiOrInter,
                    );

                    // determine the point to be suggested (acute.c:500-501)
                    if p[0] > 0.0 {
                        // there is at least one intersection point
                        // if it is between circumcenter and intersection:
                        // if it returns 1.0 this means we have a voronoi
                        // vertex within feasible region (acute.c:502-504)
                        if (voronoiOrInter[0] - 1.0).abs() <= COMP_CONST {
                            if test_triangle_angle(
                                b.as_behavior(),
                                self.vx_x(middleAngleCorner),
                                self.vx_y(middleAngleCorner),
                                self.vx_x(largestAngleCorner),
                                self.vx_y(largestAngleCorner),
                                neighborCircumcenter[0],
                                neighborCircumcenter[1],
                            ) != 0
                            {
                                // go back to circumcenter (acute.c:506-508)
                                dxFirstSuggestion = dx;
                                dyFirstSuggestion = dy;
                            } else {
                                // we are not creating a bad triangle:
                                // neighbor's circumcenter is suggested
                                // (acute.c:510-513)
                                dxFirstSuggestion = voronoiOrInter[2] - self.vx_x(torg);
                                dyFirstSuggestion = voronoiOrInter[3] - self.vx_y(torg);
                            }
                        } else {
                            // there is no voronoi vertex between
                            // intersection point and circumcenter
                            // (acute.c:516-517)
                            if test_triangle_angle(
                                b.as_behavior(),
                                self.vx_x(largestAngleCorner),
                                self.vx_y(largestAngleCorner),
                                self.vx_x(middleAngleCorner),
                                self.vx_y(middleAngleCorner),
                                inter_x,
                                inter_y,
                            ) != 0
                            {
                                // if it is inside feasible region, then
                                // insert v2; apply perturbation: find the
                                // distance between circumcenter and
                                // intersection point (acute.c:518-522)
                                d = ((inter_x - myCircumcenter[0]) * (inter_x - myCircumcenter[0])
                                    + (inter_y - myCircumcenter[1])
                                        * (inter_y - myCircumcenter[1]))
                                    .sqrt();
                                // then find the vector going from
                                // intersection point to circumcenter
                                // (acute.c:523-525)
                                ax = myCircumcenter[0] - inter_x;
                                ay = myCircumcenter[1] - inter_y;

                                ax = ax / d;
                                ay = ay / d;
                                // now calculate the new intersection point
                                // which is perturbated towards the
                                // circumcenter (acute.c:529-531)
                                inter_x = inter_x + ax * pertConst * shortestEdgeDist.sqrt();
                                inter_y = inter_y + ay * pertConst * shortestEdgeDist.sqrt();
                                if test_triangle_angle(
                                    b.as_behavior(),
                                    self.vx_x(middleAngleCorner),
                                    self.vx_y(middleAngleCorner),
                                    self.vx_x(largestAngleCorner),
                                    self.vx_y(largestAngleCorner),
                                    inter_x,
                                    inter_y,
                                ) != 0
                                {
                                    // go back to circumcenter
                                    // (acute.c:533-535)
                                    dxFirstSuggestion = dx;
                                    dyFirstSuggestion = dy;
                                } else {
                                    // intersection point is suggested
                                    // (acute.c:537-540)
                                    dxFirstSuggestion = inter_x - self.vx_x(torg);
                                    dyFirstSuggestion = inter_y - self.vx_y(torg);
                                }
                            } else {
                                // intersection point is suggested
                                // (acute.c:543-546)
                                dxFirstSuggestion = inter_x - self.vx_x(torg);
                                dyFirstSuggestion = inter_y - self.vx_y(torg);
                            }
                        }
                        // if it is an acute triangle, check if it is a
                        // good enough location: for acute triangle case,
                        // we need to check if it is ok to use either of
                        // them (acute.c:549-560)
                        if (self.vx_x(smallestAngleCorner) - myCircumcenter[0])
                            * (self.vx_x(smallestAngleCorner) - myCircumcenter[0])
                            + (self.vx_y(smallestAngleCorner) - myCircumcenter[1])
                                * (self.vx_y(smallestAngleCorner) - myCircumcenter[1])
                            > lengthConst
                                * ((self.vx_x(smallestAngleCorner)
                                    - (dxFirstSuggestion + self.vx_x(torg)))
                                    * (self.vx_x(smallestAngleCorner)
                                        - (dxFirstSuggestion + self.vx_x(torg)))
                                    + (self.vx_y(smallestAngleCorner)
                                        - (dyFirstSuggestion + self.vx_y(torg)))
                                        * (self.vx_y(smallestAngleCorner)
                                            - (dyFirstSuggestion + self.vx_y(torg))))
                        {
                            // use circumcenter (acute.c:557-559)
                            dxFirstSuggestion = dx;
                            dyFirstSuggestion = dy;
                        } // else we stick to what we have found
                    } // intersection point

                    // if it is on the boundary, meaning no neighbor
                    // triangle in this direction, try other direction
                    // (acute.c:563)
                }

                // DO THE SAME THING FOR THE OTHER DIRECTION: find the third
                // point of the neighbor triangle (acute.c:565-568)
                neighborNotFound = self.get_neighbors_vertex(
                    badotri,
                    self.vx_x(largestAngleCorner),
                    self.vx_y(largestAngleCorner),
                    self.vx_x(smallestAngleCorner),
                    self.vx_y(smallestAngleCorner),
                    &mut thirdPoint,
                    &mut neighborotri,
                );
                // find the circumcenter of the neighbor triangle: if we
                // cannot find any appropriate suggestion, we use
                // circumcenter (acute.c:569-571)
                dxSecondSuggestion = dx;
                dySecondSuggestion = dy;
                // if there is a neighbor triangle (acute.c:572-573)
                if neighborNotFound == 0 {
                    neighborvertex_1 = self.org(neighborotri);
                    neighborvertex_2 = self.dest(neighborotri);
                    neighborvertex_3 = self.apex(neighborotri);
                    // now calculate neighbor's circumcenter which is the
                    // voronoi site (acute.c:577-578)
                    let (nc_x, nc_y, _xi_tmp, _eta_tmp) = self.find_circumcenter(
                        b,
                        self.vertex_coords(neighborvertex_1),
                        self.vertex_coords(neighborvertex_2),
                        self.vertex_coords(neighborvertex_3),
                        false,
                    );
                    neighborCircumcenter[0] = nc_x;
                    neighborCircumcenter[1] = nc_y;
                    // compute petal and Voronoi edge intersection: in
                    // order to avoid degenerate cases, we need to do a
                    // vector based calculation for line (acute.c:580-585)
                    vector_x = self.vx_y(largestAngleCorner) - self.vx_y(smallestAngleCorner); // (-y, x)
                    vector_y = self.vx_x(smallestAngleCorner) - self.vx_x(largestAngleCorner);
                    vector_x = myCircumcenter[0] + vector_x;
                    vector_y = myCircumcenter[1] + vector_y;

                    // by intersecting bisectors you will end up with the
                    // one you want to walk on; then this line and circle
                    // should be intersected (acute.c:588-591)
                    circle_line_intersection(
                        myCircumcenter[0],
                        myCircumcenter[1],
                        vector_x,
                        vector_y,
                        xPetalCtr,
                        yPetalCtr,
                        petalRadius,
                        &mut p,
                    );

                    // choose the correct intersection point: calculate
                    // middle point of the longest edge(bisector) (the
                    // variable is C's xMidOfMiddleEdge, acute.c:593-596)
                    xMidOfMiddleEdge =
                        (self.vx_x(largestAngleCorner) + self.vx_x(smallestAngleCorner)) / 2.0;
                    yMidOfMiddleEdge =
                        (self.vx_y(largestAngleCorner) + self.vx_y(smallestAngleCorner)) / 2.0;
                    // we need to find correct intersection point, since
                    // line intersects circle twice; this direction is
                    // always ACUTE (acute.c:597-600)
                    isCorrect = choose_correct_point(
                        xMidOfMiddleEdge,
                        yMidOfMiddleEdge,
                        p[3],
                        p[4],
                        myCircumcenter[0],
                        myCircumcenter[1],
                        0, // (isObtuse+1)%2
                    );
                    // make sure which point is the correct one to be
                    // considered (acute.c:601-608)
                    if isCorrect == 1 {
                        inter_x = p[3];
                        inter_y = p[4];
                    } else {
                        inter_x = p[1];
                        inter_y = p[2];
                    }

                    // check if there is a Voronoi vertex between before
                    // intersection: check if the voronoi vertex is between
                    // the intersection and circumcenter (acute.c:610-613)
                    point_between_points(
                        inter_x,
                        inter_y,
                        myCircumcenter[0],
                        myCircumcenter[1],
                        neighborCircumcenter[0],
                        neighborCircumcenter[1],
                        &mut voronoiOrInter,
                    );

                    // determine the point to be suggested (acute.c:615-616)
                    if p[0] > 0.0 {
                        // there is at least one intersection point
                        // if it is between circumcenter and intersection:
                        // if it returns 1.0 this means we have a voronoi
                        // vertex within feasible region (acute.c:617-619)
                        if (voronoiOrInter[0] - 1.0).abs() <= COMP_CONST {
                            if test_triangle_angle(
                                b.as_behavior(),
                                self.vx_x(middleAngleCorner),
                                self.vx_y(middleAngleCorner),
                                self.vx_x(largestAngleCorner),
                                self.vx_y(largestAngleCorner),
                                neighborCircumcenter[0],
                                neighborCircumcenter[1],
                            ) != 0
                            {
                                // go back to circumcenter (acute.c:621-623)
                                dxSecondSuggestion = dx;
                                dySecondSuggestion = dy;
                            } else {
                                // we are not creating a bad triangle:
                                // neighbor's circumcenter is suggested
                                // (acute.c:625-628)
                                dxSecondSuggestion = voronoiOrInter[2] - self.vx_x(torg);
                                dySecondSuggestion = voronoiOrInter[3] - self.vx_y(torg);
                            }
                        } else {
                            // there is no voronoi vertex between
                            // intersection point and circumcenter
                            // (acute.c:632-633)
                            if test_triangle_angle(
                                b.as_behavior(),
                                self.vx_x(middleAngleCorner),
                                self.vx_y(middleAngleCorner),
                                self.vx_x(largestAngleCorner),
                                self.vx_y(largestAngleCorner),
                                inter_x,
                                inter_y,
                            ) != 0
                            {
                                // if it is inside feasible region, then
                                // insert v2; apply perturbation: find the
                                // distance between circumcenter and
                                // intersection point (acute.c:634-638)
                                d = ((inter_x - myCircumcenter[0]) * (inter_x - myCircumcenter[0])
                                    + (inter_y - myCircumcenter[1])
                                        * (inter_y - myCircumcenter[1]))
                                    .sqrt();
                                // then find the vector going from
                                // intersection point to circumcenter
                                // (acute.c:639-641)
                                ax = myCircumcenter[0] - inter_x;
                                ay = myCircumcenter[1] - inter_y;

                                ax = ax / d;
                                ay = ay / d;
                                // now calculate the new intersection point
                                // which is perturbated towards the
                                // circumcenter (acute.c:645-647)
                                inter_x = inter_x + ax * pertConst * shortestEdgeDist.sqrt();
                                inter_y = inter_y + ay * pertConst * shortestEdgeDist.sqrt();
                                if test_triangle_angle(
                                    b.as_behavior(),
                                    self.vx_x(middleAngleCorner),
                                    self.vx_y(middleAngleCorner),
                                    self.vx_x(largestAngleCorner),
                                    self.vx_y(largestAngleCorner),
                                    inter_x,
                                    inter_y,
                                ) != 0
                                {
                                    // go back to circumcenter
                                    // (acute.c:649-651)
                                    dxSecondSuggestion = dx;
                                    dySecondSuggestion = dy;
                                } else {
                                    // intersection point is suggested
                                    // (acute.c:653-656)
                                    dxSecondSuggestion = inter_x - self.vx_x(torg);
                                    dySecondSuggestion = inter_y - self.vx_y(torg);
                                }
                            } else {
                                // intersection point is suggested
                                // (acute.c:658-662)
                                dxSecondSuggestion = inter_x - self.vx_x(torg);
                                dySecondSuggestion = inter_y - self.vx_y(torg);
                            }
                        }
                        // if it is an acute triangle, check if it is a
                        // good enough location: for acute triangle case,
                        // we need to check if it is ok to use either of
                        // them (acute.c:665-676)
                        if (self.vx_x(smallestAngleCorner) - myCircumcenter[0])
                            * (self.vx_x(smallestAngleCorner) - myCircumcenter[0])
                            + (self.vx_y(smallestAngleCorner) - myCircumcenter[1])
                                * (self.vx_y(smallestAngleCorner) - myCircumcenter[1])
                            > lengthConst
                                * ((self.vx_x(smallestAngleCorner)
                                    - (dxSecondSuggestion + self.vx_x(torg)))
                                    * (self.vx_x(smallestAngleCorner)
                                        - (dxSecondSuggestion + self.vx_x(torg)))
                                    + (self.vx_y(smallestAngleCorner)
                                        - (dySecondSuggestion + self.vx_y(torg)))
                                        * (self.vx_y(smallestAngleCorner)
                                            - (dySecondSuggestion + self.vx_y(torg))))
                        {
                            // use circumcenter (acute.c:673-675)
                            dxSecondSuggestion = dx;
                            dySecondSuggestion = dy;
                        } // else we stick on what we have found
                    } // if it is on the boundary, meaning no neighbor
                      // triangle in this direction, the other direction
                      // might be ok (acute.c:678)
                }
                if isObtuse == 1 {
                    // obtuse: do nothing (acute.c:679-682)
                    dx = dxFirstSuggestion;
                    dy = dyFirstSuggestion;
                } else {
                    // acute: consider other direction (acute.c:683-697)
                    if justAcute
                        * ((self.vx_x(smallestAngleCorner)
                            - (dxSecondSuggestion + self.vx_x(torg)))
                            * (self.vx_x(smallestAngleCorner)
                                - (dxSecondSuggestion + self.vx_x(torg)))
                            + (self.vx_y(smallestAngleCorner)
                                - (dySecondSuggestion + self.vx_y(torg)))
                                * (self.vx_y(smallestAngleCorner)
                                    - (dySecondSuggestion + self.vx_y(torg))))
                        > (self.vx_x(smallestAngleCorner) - (dxFirstSuggestion + self.vx_x(torg)))
                            * (self.vx_x(smallestAngleCorner)
                                - (dxFirstSuggestion + self.vx_x(torg)))
                            + (self.vx_y(smallestAngleCorner)
                                - (dyFirstSuggestion + self.vx_y(torg)))
                                * (self.vx_y(smallestAngleCorner)
                                    - (dyFirstSuggestion + self.vx_y(torg)))
                    {
                        dx = dxSecondSuggestion;
                        dy = dySecondSuggestion;
                    } else {
                        dx = dxFirstSuggestion;
                        dy = dyFirstSuggestion;
                    }
                } // end if obtuse
            } // end of relocation (acute.c:700)
        } // end of almostGood (acute.c:701)

        if relocated <= 0 {
            // (acute.c:703-705)
            self.set_vx_x(circumcenter, self.vx_x(torg) + dx);
            self.set_vx_y(circumcenter, self.vx_y(torg) + dy);
        } else {
            // (acute.c:706-708)
            self.set_vx_x(circumcenter, origin_x + dx);
            self.set_vx_y(circumcenter, origin_y + dy);
        }

        // (acute.c:711-712)
        let xi = (yao * dx - xao * dy) * (2.0 * denominator);
        let eta = (xdo * dy - ydo * dx) * (2.0 * denominator);

        Ok((xi, eta))
    } // end of findNewSPLocationWithoutMaxAngle() (acute.c:714)

    // ---------------------------------------------------------------------

    /// C: findNewSPLocationWithMaxAngle (acute.c:722-1801; banner at
    /// acute.c:716-721). The -U bounded Steiner pick: the same offcenter
    /// prelude and the same smoothing/petal fork as the Without variant,
    /// with three aCute additions - the petal radius follows the max of
    /// the angle bound and the triangle's own middle angle (the minangle
    /// pick, acute.c:1048-1053), the petal-slab intersection points bound
    /// the walk (the alpha rotations, acute.c:1089-1121), and each
    /// found-direction suggestion is tested against the slab line's
    /// Voronoi intersection (lineLineIntersection) plus the
    /// minDistanceToNeigbor neighbor ring, with the exact-objective
    /// petal-slab-vs-line-inter distance comparisons (acute.c:1196-1203,
    /// 1273-1280, 1463-1470, 1535-1542).
    ///
    /// The same D26 seam mapping as the Without variant applies (the
    /// circumcenter row through the vx_set_real chokepoint, the xi/eta
    /// interpolants as the tuple return, the deletevertex funnel), plus
    /// these D27 pins: C's line_inter_x/line_inter_y are read at
    /// acute.c:1191 and 1458 by pointBetweenPoints even when line_p[0]
    /// <= 0.0 - the intersection was never computed - unobservably,
    /// because the only consumers of those reads sit behind the
    /// line_p[0] > 0.0-gated conjunctions (acute.c:1192-1203, 1270-1280,
    /// 1459-1470, 1532-1542), so the port pins the deterministic zero;
    /// and the line_vector_x/line_vector_y stores at acute.c:1159-1160
    /// and 1428-1429 are dead in C (lineLineIntersection reads
    /// vector_x/vector_y, nothing reads line_vector afterwards) and are
    /// dropped per the D19/D24 dead-store rule, as are the Without
    /// variant's dead switch stores.
    #[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:722)
    #[allow(clippy::too_many_arguments)] // C-parity: the ten-parameter C
    // signature (acute.c:722-724)
    #[allow(clippy::needless_late_init)]
    // C-parity: Hale's declaration
    // block (acute.c:726-801) keeps C's declaration-then-assignment shape
    #[allow(clippy::if_same_then_else)]
    // C-parity: the final obtuse and
    // acute arms carry verbatim identical bodies (acute.c:1638-1709 vs
    // 1712-1785)
    #[allow(clippy::assign_op_pattern)] // C-parity: the minangle, vector,
                                        // ax/ay and inter accumulation stores keep C's x = x + y and
                                        // x = x / y shapes verbatim (acute.c:1052, 1137-1138, 1220-1224,
                                        // 1295-1299, 1335-1339, 1402-1403, 1486-1490, 1557-1561, 1595-1599)
    pub(crate) fn find_new_sp_location_with_max_angle(
        &mut self,
        b: &PhaseBehavior,
        torg: u32,
        tdest: u32,
        tapex: u32,
        circumcenter: u32,
        offcenter: bool,
        badotri: Otri,
    ) -> Result<(f64, f64), MirFail> {
        // for calculating the distances of the edges (acute.c:726-728)
        let xdo: f64;
        let ydo: f64;
        let xao: f64;
        let yao: f64;
        let xda: f64;
        let yda: f64;
        let dodist: f64;
        let aodist: f64;
        let dadist: f64;
        // for exact calculation (acute.c:729-731)
        let denominator: f64;
        let mut dx: f64;
        let mut dy: f64;
        let dxoff: f64;
        let dyoff: f64;

        // keeps the difference of coordinates edge (acute.c:734-735). The
        // xMiddleEdge/yMiddleEdge/xLongestEdge/yLongestEdge stores of C's
        // switch (acute.c:846-848 and the five further arms) are dead in C
        // (never read anywhere) and are dropped (D27, the D19/D24
        // dead-store rule).
        let xShortestEdge: f64;
        let yShortestEdge: f64;
        // keeps the square of edge lengths (acute.c:737-738)
        let shortestEdgeDist: f64;
        let middleEdgeDist: f64;
        let longestEdgeDist: f64;
        // keeps the vertices according to the angle incident to that
        // vertex in a triangle (acute.c:740-741); the NULL handles mirror
        // C's NULL vertex pointers, and the orientation switch below
        // assigns all three before any read.
        let smallestAngleCorner: u32;
        let middleAngleCorner: u32;
        let largestAngleCorner: u32;
        // keeps the type of orientation of the triangle (acute.c:743-744)
        let orientation: i32;
        // keeps the coordinates of circumcenter of itself and neighbor
        // triangle circumcenter (acute.c:745-746); zero-init (D27, the D24
        // pin class): the found-direction findcircumcenter writes
        // neighborCircumcenter before any read.
        let mut myCircumcenter = [0.0f64; 2];
        let mut neighborCircumcenter = [0.0f64; 2];
        // keeps if bad triangle is almost good or not (acute.c:748-749)
        let mut almostGood = 0;
        // keeps the cosine of the largest angle (acute.c:750-751)
        let cosMaxAngle: f64;
        let isObtuse: i32; // 1: obtuse 0: nonobtuse (acute.c:752)
                           // keeps the radius of petal (acute.c:753-754)
        let petalRadius: f64;
        // in order to make sure that the circumcircle of the bad triangle
        // is greater than petal (acute.c:787): the minangle pick of the
        // petal block
        let mut minangle: f64;
        // for calculating petal center (acute.c:755-757)
        let xPetalCtr_1: f64;
        let yPetalCtr_1: f64;
        let xPetalCtr_2: f64;
        let yPetalCtr_2: f64;
        let xPetalCtr: f64;
        let yPetalCtr: f64;
        let xMidOfShortestEdge: f64;
        let yMidOfShortestEdge: f64;
        let dxcenter1: f64;
        let dycenter1: f64;
        let dxcenter2: f64;
        let dycenter2: f64;
        // for finding neighbor (acute.c:758-760); zero-init (D27, the D24
        // pin class): getNeighborsVertex writes the neighbor handle on
        // every path (acute.c:2238).
        let mut neighborotri = Otri {
            tri: DUMMY_TRI,
            orient: 0,
        };
        let mut thirdPoint = [0.0f64; 2];
        // the two-direction hull flags (acute.c:798-799)
        let neighborNotFound_first: i32;
        let neighborNotFound_second: i32;
        // for keeping the vertices of the neighbor triangle (acute.c:761-
        // 764); the NULL initializers are dead stores (every read sits
        // inside the found branches that assigned them first, acute.c:
        // 1130-1132, 1394-1396) and drop per D27.
        let mut neighborvertex_1: u32;
        let mut neighborvertex_2: u32;
        let mut neighborvertex_3: u32;
        // dummy variables (acute.c:766-767): C's xi_tmp/eta_tmp catch the
        // neighbor findcircumcenter's interpolant writes that no one ever
        // reads; the ignored tuple elements below are their mirror.
        // for petal intersection (acute.c:768-770); zero-init (D27, the
        // D24 pin class): the found directions write p and voronoiOrInter
        // through their intersections before any read.
        let mut vector_x: f64;
        let mut vector_y: f64;
        let xMidOfLongestEdge: f64;
        let yMidOfLongestEdge: f64;
        let mut inter_x: f64;
        let mut inter_y: f64;
        let mut p = [0.0f64; 5];
        let mut voronoiOrInter = [0.0f64; 4];
        let mut isCorrect: i32;
        // for vector calculations in perturbation (acute.c:772-773)
        let mut ax: f64;
        let mut ay: f64;
        let mut d: f64;
        let pertConst = 0.06; // perturbation constant (acute.c:774)
        let lengthConst = 1.0; // used at comparing circumcenter's distance
                               // to proposed point's distance (acute.c:776)
        let justAcute = 1.0; // used for making the program working for one
                             // direction only (acute.c:777)
                             // for smoothing (acute.c:778-780); zero-init (D27, the D24 pin
                             // class): the relocated branch writes newloc through doSmoothing
                             // before the reads.
        let mut relocated = 0; // used to differentiate between calling
                               // the deletevertex and just proposing a steiner point (acute.c:779)
        let mut newloc = [0.0f64; 2]; // new location suggested by smoothing
                                      // zero-init (D27): C leaves both indeterminate (acute.c:781); the
                                      // only read (acute.c:1795-1796) sits behind relocated > 0, which
                                      // re-stores both first (acute.c:1024-1025).
        let mut origin_x: f64 = 0.0; // for keeping torg safe (acute.c:781)
        let mut origin_y: f64 = 0.0;
        let mut delotri: Otri; // keeping the original orientation for
                               // relocation process (acute.c:782)
                               // keeps the first and second direction suggested points
                               // (acute.c:783-784)
        let mut dxFirstSuggestion: f64;
        let mut dyFirstSuggestion: f64;
        let mut dxSecondSuggestion: f64;
        let mut dySecondSuggestion: f64;
        // second direction variables (acute.c:785-786)
        let xMidOfMiddleEdge: f64;
        let yMidOfMiddleEdge: f64;

        // for calculating the slab: two points of the line (acute.c:788-789)
        let mut linepnt1_x: f64;
        let mut linepnt1_y: f64;
        let mut linepnt2_x: f64;
        let mut linepnt2_y: f64;
        // C leaves line_inter_x/line_inter_y indeterminate at the
        // declaration (acute.c:790); the found-direction pointBetweenPoints
        // reads them at acute.c:1191 and 1458 even when line_p[0] <= 0.0
        // (the intersection was never computed), unobservably - their only
        // consumers sit behind the line_p[0] > 0.0-gated conjunctions - so
        // the port pins the deterministic zero (D27, the D24 pin class).
        let mut line_inter_x = 0.0f64;
        let mut line_inter_y = 0.0f64;
        // used for getting the return values of functions related to line
        // intersection (acute.c:792); zero-init (D27, the D24 pin class):
        // line_p[0] guards the reads of its slots.
        let mut line_p = [0.0f64; 3];
        let mut line_result = [0.0f64; 4];
        // intersection of slab and the petal (acute.c:794-796)
        let petal_slab_inter_x_first: f64;
        let petal_slab_inter_y_first: f64;
        let petal_slab_inter_x_second: f64;
        let petal_slab_inter_y_second: f64;
        // the petal bisector tip and its two slab rotations, plus the
        // slab block's distance/angle scratch (acute.c:797-801)
        let x_1: f64;
        let y_1: f64;
        let x_2: f64;
        let y_2: f64;
        let petal_bisector_x: f64;
        let petal_bisector_y: f64;
        let dist: f64;
        let alpha: f64;
        // the slab block's unit vector (acute.c:791); C's later stores at
        // acute.c:1159-1160 and 1428-1429 are dead (dropped, D27), so the
        // pair needs no mut.
        let line_vector_x: f64;
        let line_vector_y: f64;
        // END OF HALE'S VARIABLES (acute.c:801)

        // C: m->circumcentercount++; (acute.c:803)
        self.tallies.circumcentercount += 1;

        /* Compute the circumcenter of the triangle. */
        // C: xdo = tdest[0] - torg[0]; ... yda = tapex[1] - tdest[1];
        // (acute.c:806-811)
        xdo = self.vx_x(tdest) - self.vx_x(torg);
        ydo = self.vx_y(tdest) - self.vx_y(torg);
        xao = self.vx_x(tapex) - self.vx_x(torg);
        yao = self.vx_y(tapex) - self.vx_y(torg);
        xda = self.vx_x(tapex) - self.vx_x(tdest);
        yda = self.vx_y(tapex) - self.vx_y(tdest);
        // keeps the square of the distances (acute.c:812-816)
        dodist = xdo * xdo + ydo * ydo;
        aodist = xao * xao + yao * yao;
        dadist = (self.vx_x(tdest) - self.vx_x(tapex)) * (self.vx_x(tdest) - self.vx_x(tapex))
            + (self.vx_y(tdest) - self.vx_y(tapex)) * (self.vx_y(tdest) - self.vx_y(tapex));
        // checking if the user wanted exact arithmetic or not (acute.c:817)
        if b.noexact {
            denominator = 0.5 / (xdo * yao - xao * ydo);
        } else {
            /* Use the counterclockwise() routine to ensure a positive (and */
            /*   reasonably accurate) result, avoiding any possibility of   */
            /*   division by zero.                                          */
            denominator = 0.5
                / self.counterclockwise(
                    b,
                    self.vertex_coords(tdest),
                    self.vertex_coords(tapex),
                    self.vertex_coords(torg),
                );
            /* Don't count the above as an orientation test. */
            self.tallies.counterclockcount -= 1;
        }
        // calculate the circumcenter in terms of distance to origin point
        // (acute.c:828-830)
        dx = (yao * dodist - ydo * aodist) * denominator;
        dy = (xdo * aodist - xao * dodist) * denominator;
        // for debugging and for keeping circumcenter to use later:
        // coordinate value of the circumcenter (acute.c:831-834)
        myCircumcenter[0] = self.vx_x(torg) + dx;
        myCircumcenter[1] = self.vx_y(torg) + dy;

        delotri = badotri; // save for later (acute.c:836)
                           // FINDING THE ORIENTATION OF TRIANGLE: find the orientation of
                           // the triangle, basically shortest and longest edges (acute.c:843)
        orientation = longest_shortest_edge(aodist, dadist, dodist);
        match orientation {
            123 => {
                // assign necessary information (acute.c:842)
                // smallest angle corner: dest
                // largest angle corner: apex
                xShortestEdge = xao;
                yShortestEdge = yao;
                shortestEdgeDist = aodist;
                middleEdgeDist = dadist;
                longestEdgeDist = dodist;
                smallestAngleCorner = tdest;
                middleAngleCorner = torg;
                largestAngleCorner = tapex;
            }
            132 => {
                // assign necessary information (acute.c:858)
                // smallest angle corner: dest
                // largest angle corner: org
                xShortestEdge = xao;
                yShortestEdge = yao;
                shortestEdgeDist = aodist;
                middleEdgeDist = dodist;
                longestEdgeDist = dadist;
                smallestAngleCorner = tdest;
                middleAngleCorner = tapex;
                largestAngleCorner = torg;
            }
            213 => {
                // assign necessary information (acute.c:874)
                // smallest angle corner: org
                // largest angle corner: apex
                xShortestEdge = xda;
                yShortestEdge = yda;
                shortestEdgeDist = dadist;
                middleEdgeDist = aodist;
                longestEdgeDist = dodist;
                smallestAngleCorner = torg;
                middleAngleCorner = tdest;
                largestAngleCorner = tapex;
            }
            231 => {
                // assign necessary information (acute.c:889)
                // smallest angle corner: org
                // largest angle corner: dest
                xShortestEdge = xda;
                yShortestEdge = yda;
                shortestEdgeDist = dadist;
                middleEdgeDist = dodist;
                longestEdgeDist = aodist;
                smallestAngleCorner = torg;
                middleAngleCorner = tapex;
                largestAngleCorner = tdest;
            }
            312 => {
                // assign necessary information (acute.c:904)
                // smallest angle corner: apex
                // largest angle corner: org
                xShortestEdge = xdo;
                yShortestEdge = ydo;
                shortestEdgeDist = dodist;
                middleEdgeDist = aodist;
                longestEdgeDist = dadist;
                smallestAngleCorner = tapex;
                middleAngleCorner = tdest;
                largestAngleCorner = torg;
            }
            321 => {
                // assign necessary information (acute.c:919)
                // smallest angle corner: apex
                // largest angle corner: dest
                xShortestEdge = xdo;
                yShortestEdge = ydo;
                shortestEdgeDist = dodist;
                middleEdgeDist = dadist;
                longestEdgeDist = aodist;
                smallestAngleCorner = tapex;
                middleAngleCorner = torg;
                largestAngleCorner = tdest;
            }
            // C's switch has no default arm (acute.c:841-935); the six
            // codes are exhaustive over longestShortestEdge's returns
            // (acute.c:1847).
            _ => unreachable!("orientation is one of the six codes (acute.c:841)"),
        } // end of switch (acute.c:935)
          // check for offcenter condition (acute.c:936-937)
        if offcenter && b.offconstant > 0.0 {
            // origin has the smallest angle (acute.c:938-939)
            if orientation == 213 || orientation == 231 {
                /* Find the position of the off-center, as described by Alper Ungor. */
                dxoff = 0.5 * xShortestEdge - b.offconstant * yShortestEdge;
                dyoff = 0.5 * yShortestEdge + b.offconstant * xShortestEdge;
                /* If the off-center is closer to destination than the */
                /*   circumcenter, use the off-center instead.        */
                // REALLY BAD CASE (acute.c:945-950)
                if dxoff * dxoff + dyoff * dyoff < (dx - xdo) * (dx - xdo) + (dy - ydo) * (dy - ydo)
                {
                    dx = xdo + dxoff;
                    dy = ydo + dyoff;
                }
                // ALMOST GOOD CASE (acute.c:951-954)
                else {
                    almostGood = 1;
                }
            }
            // destination has the smallest angle (acute.c:955-956)
            else if orientation == 123 || orientation == 132 {
                /* Find the position of the off-center, as described by Alper Ungor. */
                dxoff = 0.5 * xShortestEdge + b.offconstant * yShortestEdge;
                dyoff = 0.5 * yShortestEdge - b.offconstant * xShortestEdge;
                /* If the off-center is closer to the origin than the */
                /*   circumcenter, use the off-center instead.        */
                // REALLY BAD CASE (acute.c:962-966)
                if dxoff * dxoff + dyoff * dyoff < dx * dx + dy * dy {
                    dx = dxoff;
                    dy = dyoff;
                }
                // ALMOST GOOD CASE (acute.c:967-970)
                else {
                    almostGood = 1;
                }
            }
            // apex has the smallest angle: orientation == 312 || 321
            // (acute.c:971-972)
            else {
                /* Find the position of the off-center, as described by Alper Ungor. */
                dxoff = 0.5 * xShortestEdge - b.offconstant * yShortestEdge;
                dyoff = 0.5 * yShortestEdge + b.offconstant * xShortestEdge;
                /* If the off-center is closer to the origin than the */
                /*   circumcenter, use the off-center instead.        */
                // REALLY BAD CASE (acute.c:978-982)
                if dxoff * dxoff + dyoff * dyoff < dx * dx + dy * dy {
                    dx = dxoff;
                    dy = dyoff;
                }
                // ALMOST GOOD CASE (acute.c:983-986)
                else {
                    almostGood = 1;
                }
            }
        }
        // if the bad triangle is almost good, apply our approach
        // (acute.c:989-990)
        if almostGood == 1 {
            // calculate cosine of largest angle (acute.c:992-993)
            cosMaxAngle = (middleEdgeDist + shortestEdgeDist - longestEdgeDist)
                / (2.0 * middleEdgeDist.sqrt() * shortestEdgeDist.sqrt());
            if cosMaxAngle < 0.0 {
                // obtuse (acute.c:994-996)
                isObtuse = 1;
            } else if (cosMaxAngle - 0.0).abs() <= COMP_CONST {
                // right triangle (largest angle is 90 degrees)
                // (acute.c:997-999)
                isObtuse = 1;
            } else {
                // nonobtuse (acute.c:1000-1002)
                isObtuse = 0;
            }
            // RELOCATION (LOCAL SMOOTHING): check for possible relocation
            // of one of triangle's points (acute.c:1004-1019)
            relocated = self.do_smoothing(b, delotri, torg, tdest, tapex, &mut newloc);
            // if relocation is possible, delete that vertex and insert a
            // vertex at the new location (acute.c:1020-1021)
            if relocated > 0 {
                dx = newloc[0] - self.vx_x(torg);
                dy = newloc[1] - self.vx_y(torg);
                origin_x = self.vx_x(torg); // keep for later use
                origin_y = self.vx_y(torg); // (acute.c:1024-1025)
                match relocated {
                    1 => {
                        // C: deletevertex(m,b,&delotri); (acute.c:1029)
                        self.delete_vertex(b, &mut delotri)?;
                    }
                    2 => {
                        // C: lnextself(delotri); deletevertex(m,b,&delotri);
                        // (acute.c:1033-1034)
                        delotri.lnext_self();
                        self.delete_vertex(b, &mut delotri)?;
                    }
                    3 => {
                        // C: lprevself(delotri); deletevertex(m,b,&delotri);
                        // (acute.c:1038-1039)
                        delotri.lprev_self();
                        self.delete_vertex(b, &mut delotri)?;
                    }
                    // C's switch has no default arm (acute.c:1026-1042);
                    // doSmoothing returns 0 or the flag values 1, 2, 3
                    // (acute.c:2034).
                    _ => {}
                }
            } else {
                // calculate radius of the petal according to angle
                // constraint: first find the visible region, PETAL; find
                // the center of the circle and radius (acute.c:1044-1046)
                // choose minimum angle as the maximum of quality angle
                // and the minimum angle of the bad triangle: if the
                // triangle's own middle angle wins, add the 0.5 guard
                // (acute.c:1047-1053)
                minangle = ((middleEdgeDist + longestEdgeDist - shortestEdgeDist)
                    / (2.0 * middleEdgeDist.sqrt() * longestEdgeDist.sqrt()))
                .acos()
                    * 180.0
                    / PI;
                if b.minangle > minangle {
                    minangle = b.minangle;
                } else {
                    minangle = minangle + 0.5;
                }
                petalRadius = shortestEdgeDist.sqrt() / (2.0 * (minangle * PI / 180.0).sin()); // (acute.c:1054)
                                                                                               // compute two possible centers of the petal: finding the
                                                                                               // center, first find the middle point of smallest edge
                                                                                               // (acute.c:1055-1059)
                xMidOfShortestEdge =
                    (self.vx_x(middleAngleCorner) + self.vx_x(largestAngleCorner)) / 2.0;
                yMidOfShortestEdge =
                    (self.vx_y(middleAngleCorner) + self.vx_y(largestAngleCorner)) / 2.0;
                // two possible centers (acute.c:1060-1069)
                xPetalCtr_1 = xMidOfShortestEdge
                    + (petalRadius * petalRadius - (shortestEdgeDist / 4.0)).sqrt()
                        * (self.vx_y(middleAngleCorner) - self.vx_y(largestAngleCorner))
                        / shortestEdgeDist.sqrt();
                yPetalCtr_1 = yMidOfShortestEdge
                    + (petalRadius * petalRadius - (shortestEdgeDist / 4.0)).sqrt()
                        * (self.vx_x(largestAngleCorner) - self.vx_x(middleAngleCorner))
                        / shortestEdgeDist.sqrt();
                xPetalCtr_2 = xMidOfShortestEdge
                    - (petalRadius * petalRadius - (shortestEdgeDist / 4.0)).sqrt()
                        * (self.vx_y(middleAngleCorner) - self.vx_y(largestAngleCorner))
                        / shortestEdgeDist.sqrt();
                yPetalCtr_2 = yMidOfShortestEdge
                    - (petalRadius * petalRadius - (shortestEdgeDist / 4.0)).sqrt()
                        * (self.vx_x(largestAngleCorner) - self.vx_x(middleAngleCorner))
                        / shortestEdgeDist.sqrt();
                // find the correct circle since there will be two possible
                // circles: calculate the distance to smallest angle corner
                // (acute.c:1070-1075)
                dxcenter1 = (xPetalCtr_1 - self.vx_x(smallestAngleCorner))
                    * (xPetalCtr_1 - self.vx_x(smallestAngleCorner));
                dycenter1 = (yPetalCtr_1 - self.vx_y(smallestAngleCorner))
                    * (yPetalCtr_1 - self.vx_y(smallestAngleCorner));
                dxcenter2 = (xPetalCtr_2 - self.vx_x(smallestAngleCorner))
                    * (xPetalCtr_2 - self.vx_x(smallestAngleCorner));
                dycenter2 = (yPetalCtr_2 - self.vx_y(smallestAngleCorner))
                    * (yPetalCtr_2 - self.vx_y(smallestAngleCorner));

                // whichever is closer to smallest angle corner, it must be
                // the center (acute.c:1077-1082)
                if dxcenter1 + dycenter1 <= dxcenter2 + dycenter2 {
                    xPetalCtr = xPetalCtr_1;
                    yPetalCtr = yPetalCtr_1;
                } else {
                    xPetalCtr = xPetalCtr_2;
                    yPetalCtr = yPetalCtr_2;
                }

                // find the third point of the neighbor triangle
                // (acute.c:1084-1085)
                neighborNotFound_first = self.get_neighbors_vertex(
                    badotri,
                    self.vx_x(middleAngleCorner),
                    self.vx_y(middleAngleCorner),
                    self.vx_x(smallestAngleCorner),
                    self.vx_y(smallestAngleCorner),
                    &mut thirdPoint,
                    &mut neighborotri,
                );
                // find the circumcenter of the neighbor triangle: if we
                // cannot find any appropriate suggestion, we use
                // circumcenter (acute.c:1087-1088)
                dxFirstSuggestion = dx;
                dyFirstSuggestion = dy;

                // before checking the neighbor, find the petal and slab
                // intersections (acute.c:1090): calculate the intersection
                // point of the petal and the slab lines; first find the
                // vector: distance between xmid and petal center
                // (acute.c:1091-1093)
                dist = ((xPetalCtr - xMidOfShortestEdge) * (xPetalCtr - xMidOfShortestEdge)
                    + (yPetalCtr - yMidOfShortestEdge) * (yPetalCtr - yMidOfShortestEdge))
                    .sqrt();
                // find the unit vector goes from mid point to petal center
                // (acute.c:1094-1096)
                line_vector_x = (xPetalCtr - xMidOfShortestEdge) / dist;
                line_vector_y = (yPetalCtr - yMidOfShortestEdge) / dist;
                // find the third point other than p and q (acute.c:1097-1099)
                petal_bisector_x = xPetalCtr + line_vector_x * petalRadius;
                petal_bisector_y = yPetalCtr + line_vector_y * petalRadius;
                // the slab half-angle in radians (acute.c:1100)
                alpha = (2.0 * b.maxangle + minangle - 180.0) * PI / 180.0;
                // rotate the vector cw around the petal center
                // (acute.c:1101-1103)
                x_1 = petal_bisector_x * alpha.cos() + petal_bisector_y * alpha.sin() + xPetalCtr
                    - xPetalCtr * alpha.cos()
                    - yPetalCtr * alpha.sin();
                y_1 = -petal_bisector_x * alpha.sin()
                    + petal_bisector_y * alpha.cos()
                    + yPetalCtr
                    + xPetalCtr * alpha.sin()
                    - yPetalCtr * alpha.cos();
                // rotate the vector ccw around the petal center
                // (acute.c:1104-1106)
                x_2 = petal_bisector_x * alpha.cos() - petal_bisector_y * alpha.sin() + xPetalCtr
                    - xPetalCtr * alpha.cos()
                    + yPetalCtr * alpha.sin();
                y_2 = petal_bisector_x * alpha.sin() + petal_bisector_y * alpha.cos() + yPetalCtr
                    - xPetalCtr * alpha.sin()
                    - yPetalCtr * alpha.cos();
                // we need to find correct intersection point, since there
                // are two possibilities; weather it is obtuse/acute the one
                // closer to the minimum angle corner is the first direction
                // (acute.c:1107-1109)
                isCorrect = choose_correct_point(
                    x_2,
                    y_2,
                    self.vx_x(middleAngleCorner),
                    self.vx_y(middleAngleCorner),
                    x_1,
                    y_1,
                    1,
                );
                // make sure which point is the correct one to be
                // considered (acute.c:1110-1121)
                if isCorrect == 1 {
                    petal_slab_inter_x_first = x_1;
                    petal_slab_inter_y_first = y_1;
                    petal_slab_inter_x_second = x_2;
                    petal_slab_inter_y_second = y_2;
                } else {
                    petal_slab_inter_x_first = x_2;
                    petal_slab_inter_y_first = y_2;
                    petal_slab_inter_x_second = x_1;
                    petal_slab_inter_y_second = y_1;
                }
                // choose the correct intersection point: calculate middle
                // point of the longest edge(bisector) (acute.c:1122-1125)
                xMidOfLongestEdge =
                    (self.vx_x(middleAngleCorner) + self.vx_x(smallestAngleCorner)) / 2.0;
                yMidOfLongestEdge =
                    (self.vx_y(middleAngleCorner) + self.vx_y(smallestAngleCorner)) / 2.0;
                // if there is a neighbor triangle (acute.c:1126-1127)
                if neighborNotFound_first == 0 {
                    neighborvertex_1 = self.org(neighborotri);
                    neighborvertex_2 = self.dest(neighborotri);
                    neighborvertex_3 = self.apex(neighborotri);
                    // now calculate neighbor's circumcenter which is the
                    // voronoi site (acute.c:1130-1131); C's dummy xi_tmp/
                    // eta_tmp out-pointers are the ignored tuple elements
                    let (nc_x, nc_y, _xi_tmp, _eta_tmp) = self.find_circumcenter(
                        b,
                        self.vertex_coords(neighborvertex_1),
                        self.vertex_coords(neighborvertex_2),
                        self.vertex_coords(neighborvertex_3),
                        false,
                    );
                    neighborCircumcenter[0] = nc_x;
                    neighborCircumcenter[1] = nc_y;
                    // compute petal and Voronoi edge intersection: in
                    // order to avoid degenerate cases, we need to do a
                    // vector based calculation for line (acute.c:1134-1138)
                    vector_x = self.vx_y(middleAngleCorner) - self.vx_y(smallestAngleCorner); // (-y, x)
                    vector_y = self.vx_x(smallestAngleCorner) - self.vx_x(middleAngleCorner);
                    vector_x = myCircumcenter[0] + vector_x;
                    vector_y = myCircumcenter[1] + vector_y;

                    // by intersecting bisectors you will end up with the
                    // one you want to walk on; then this line and circle
                    // should be intersected (acute.c:1139-1142)
                    circle_line_intersection(
                        myCircumcenter[0],
                        myCircumcenter[1],
                        vector_x,
                        vector_y,
                        xPetalCtr,
                        yPetalCtr,
                        petalRadius,
                        &mut p,
                    );
                    // we need to find correct intersection point, since
                    // line intersects circle twice (acute.c:1143-1145)
                    isCorrect = choose_correct_point(
                        xMidOfLongestEdge,
                        yMidOfLongestEdge,
                        p[3],
                        p[4],
                        myCircumcenter[0],
                        myCircumcenter[1],
                        isObtuse,
                    );
                    // make sure which point is the correct one to be
                    // considered (acute.c:1147-1153)
                    if isCorrect == 1 {
                        inter_x = p[3];
                        inter_y = p[4];
                    } else {
                        inter_x = p[1];
                        inter_y = p[2];
                    }

                    // calculate the intersection of angle lines and Voronoi:
                    // for slab calculation (acute.c:1154-1157)
                    linepnt1_x = self.vx_x(middleAngleCorner);
                    linepnt1_y = self.vx_y(middleAngleCorner);
                    // C: line_vector_x = largestAngleCorner[0] -
                    // middleAngleCorner[0]; line_vector_y =
                    // largestAngleCorner[1] - middleAngleCorner[1];
                    // (acute.c:1159-1160): both stores are dead in C - the
                    // lineLineIntersection below reads vector_x/vector_y
                    // and nothing reads line_vector afterwards - and are
                    // dropped (D27, the D19/D24 dead-store rule).
                    linepnt2_x = petal_slab_inter_x_first;
                    linepnt2_y = petal_slab_inter_y_first;
                    // now calculate the intersection of two lines: lines
                    // are given with a point and a vector respectively
                    // (acute.c:1165)
                    line_line_intersection(
                        myCircumcenter[0],
                        myCircumcenter[1],
                        vector_x,
                        vector_y,
                        linepnt1_x,
                        linepnt1_y,
                        linepnt2_x,
                        linepnt2_y,
                        &mut line_p,
                    );
                    // check if there is a suitable intersection
                    // (acute.c:1166-1169): C's else arm (acute.c:1170-1176)
                    // is the _DEBUG printf pair, compiled out of the
                    // pinned oracle build
                    if line_p[0] > 0.0 {
                        line_inter_x = line_p[1];
                        line_inter_y = line_p[2];
                    }
                    // check if there is a Voronoi vertex between before
                    // intersection: check if the voronoi vertex is between
                    // the intersection and circumcenter (acute.c:1179-1182)
                    point_between_points(
                        inter_x,
                        inter_y,
                        myCircumcenter[0],
                        myCircumcenter[1],
                        neighborCircumcenter[0],
                        neighborCircumcenter[1],
                        &mut voronoiOrInter,
                    );

                    // determine the point to be suggested (acute.c:1184-1185)
                    if p[0] > 0.0 {
                        // there is at least one intersection point
                        // if it is between circumcenter and intersection:
                        // if it returns 1.0 this means we have a voronoi
                        // vertex within feasible region (acute.c:1186-1188)
                        if (voronoiOrInter[0] - 1.0).abs() <= COMP_CONST {
                            // now check if the line intersection is
                            // between circumcenter and voronoi
                            // (acute.c:1189-1191)
                            point_between_points(
                                voronoiOrInter[2],
                                voronoiOrInter[3],
                                myCircumcenter[0],
                                myCircumcenter[1],
                                line_inter_x,
                                line_inter_y,
                                &mut line_result,
                            );
                            // now check if we can go further by picking the
                            // slab line and petal intersection
                            // (acute.c:1192)
                            if (line_result[0] - 1.0).abs() <= COMP_CONST && line_p[0] > 0.0 {
                                // calculate the distance to the smallest
                                // angle corner; check if we create a bad
                                // triangle or not (acute.c:1193-1203)
                                if ((self.vx_x(smallestAngleCorner) - petal_slab_inter_x_first)
                                    * (self.vx_x(smallestAngleCorner) - petal_slab_inter_x_first)
                                    + (self.vx_y(smallestAngleCorner) - petal_slab_inter_y_first)
                                        * (self.vx_y(smallestAngleCorner)
                                            - petal_slab_inter_y_first)
                                    > lengthConst
                                        * ((self.vx_x(smallestAngleCorner) - line_inter_x)
                                            * (self.vx_x(smallestAngleCorner) - line_inter_x)
                                            + (self.vx_y(smallestAngleCorner) - line_inter_y)
                                                * (self.vx_y(smallestAngleCorner) - line_inter_y)))
                                    && test_triangle_angle(
                                        b.as_behavior(),
                                        self.vx_x(middleAngleCorner),
                                        self.vx_y(middleAngleCorner),
                                        self.vx_x(largestAngleCorner),
                                        self.vx_y(largestAngleCorner),
                                        petal_slab_inter_x_first,
                                        petal_slab_inter_y_first,
                                    ) != 0
                                    && self.min_distance_to_neighbor(
                                        b,
                                        petal_slab_inter_x_first,
                                        petal_slab_inter_y_first,
                                        &mut neighborotri,
                                    )? > self.min_distance_to_neighbor(
                                        b,
                                        line_inter_x,
                                        line_inter_y,
                                        &mut neighborotri,
                                    )?
                                {
                                    // check the neighbor's vertices also,
                                    // which one if better: slab and petal
                                    // intersection is advised
                                    // (acute.c:1205-1209)
                                    dxFirstSuggestion = petal_slab_inter_x_first - self.vx_x(torg);
                                    dyFirstSuggestion = petal_slab_inter_y_first - self.vx_y(torg);
                                } else {
                                    // slab intersection point is further
                                    // away (acute.c:1210-1211)
                                    if test_triangle_angle(
                                        b.as_behavior(),
                                        self.vx_x(middleAngleCorner),
                                        self.vx_y(middleAngleCorner),
                                        self.vx_x(largestAngleCorner),
                                        self.vx_y(largestAngleCorner),
                                        line_inter_x,
                                        line_inter_y,
                                    ) != 0
                                    {
                                        // apply perturbation: find the
                                        // distance between circumcenter
                                        // and intersection point
                                        // (acute.c:1212-1216)
                                        d = ((line_inter_x - myCircumcenter[0])
                                            * (line_inter_x - myCircumcenter[0])
                                            + (line_inter_y - myCircumcenter[1])
                                                * (line_inter_y - myCircumcenter[1]))
                                            .sqrt();
                                        // then find the vector going from
                                        // intersection point to
                                        // circumcenter (acute.c:1217-1219)
                                        ax = myCircumcenter[0] - line_inter_x;
                                        ay = myCircumcenter[1] - line_inter_y;

                                        ax = ax / d;
                                        ay = ay / d;
                                        // now calculate the new
                                        // intersection point which is
                                        // perturbated towards the
                                        // circumcenter (acute.c:1223-1224)
                                        line_inter_x =
                                            line_inter_x + ax * pertConst * shortestEdgeDist.sqrt();
                                        line_inter_y =
                                            line_inter_y + ay * pertConst * shortestEdgeDist.sqrt();
                                        if test_triangle_angle(
                                            b.as_behavior(),
                                            self.vx_x(middleAngleCorner),
                                            self.vx_y(middleAngleCorner),
                                            self.vx_x(largestAngleCorner),
                                            self.vx_y(largestAngleCorner),
                                            line_inter_x,
                                            line_inter_y,
                                        ) != 0
                                        {
                                            // go back to circumcenter
                                            // (acute.c:1226-1228)
                                            dxFirstSuggestion = dx;
                                            dyFirstSuggestion = dy;
                                        } else {
                                            // intersection point is
                                            // suggested (acute.c:1230-1234)
                                            dxFirstSuggestion = line_inter_x - self.vx_x(torg);
                                            dyFirstSuggestion = line_inter_y - self.vx_y(torg);
                                        }
                                    } else {
                                        // we are not creating a bad
                                        // triangle: slab intersection is
                                        // advised (acute.c:1240-1243):
                                        // C assigns line_result[2]/[3] -
                                        // the pointBetweenPoints output,
                                        // not the slab intersection
                                        dxFirstSuggestion = line_result[2] - self.vx_x(torg);
                                        dyFirstSuggestion = line_result[3] - self.vx_y(torg);
                                    }
                                }
                            } else {
                                // NOW APPLY A BREADTH-FIRST SEARCH ON THE
                                // VORONOI (acute.c:1248-1263)
                                if test_triangle_angle(
                                    b.as_behavior(),
                                    self.vx_x(middleAngleCorner),
                                    self.vx_y(middleAngleCorner),
                                    self.vx_x(largestAngleCorner),
                                    self.vx_y(largestAngleCorner),
                                    neighborCircumcenter[0],
                                    neighborCircumcenter[1],
                                ) != 0
                                {
                                    dxFirstSuggestion = dx;
                                    dyFirstSuggestion = dy;
                                } else {
                                    dxFirstSuggestion = voronoiOrInter[2] - self.vx_x(torg);
                                    dyFirstSuggestion = voronoiOrInter[3] - self.vx_y(torg);
                                }
                            }
                        } else {
                            // there is no voronoi vertex between
                            // intersection point and circumcenter
                            // (acute.c:1266-1269)
                            point_between_points(
                                inter_x,
                                inter_y,
                                myCircumcenter[0],
                                myCircumcenter[1],
                                line_inter_x,
                                line_inter_y,
                                &mut line_result,
                            );
                            // check if we can go further by picking the
                            // slab line and petal intersection
                            // (acute.c:1270)
                            if (line_result[0] - 1.0).abs() <= COMP_CONST && line_p[0] > 0.0 {
                                // calculate the distance to the smallest
                                // angle corner; check if we create a bad
                                // triangle or not (acute.c:1271-1280)
                                if ((self.vx_x(smallestAngleCorner) - petal_slab_inter_x_first)
                                    * (self.vx_x(smallestAngleCorner) - petal_slab_inter_x_first)
                                    + (self.vx_y(smallestAngleCorner) - petal_slab_inter_y_first)
                                        * (self.vx_y(smallestAngleCorner)
                                            - petal_slab_inter_y_first)
                                    > lengthConst
                                        * ((self.vx_x(smallestAngleCorner) - line_inter_x)
                                            * (self.vx_x(smallestAngleCorner) - line_inter_x)
                                            + (self.vx_y(smallestAngleCorner) - line_inter_y)
                                                * (self.vx_y(smallestAngleCorner) - line_inter_y)))
                                    && test_triangle_angle(
                                        b.as_behavior(),
                                        self.vx_x(middleAngleCorner),
                                        self.vx_y(middleAngleCorner),
                                        self.vx_x(largestAngleCorner),
                                        self.vx_y(largestAngleCorner),
                                        petal_slab_inter_x_first,
                                        petal_slab_inter_y_first,
                                    ) != 0
                                    && self.min_distance_to_neighbor(
                                        b,
                                        petal_slab_inter_x_first,
                                        petal_slab_inter_y_first,
                                        &mut neighborotri,
                                    )? > self.min_distance_to_neighbor(
                                        b,
                                        line_inter_x,
                                        line_inter_y,
                                        &mut neighborotri,
                                    )?
                                {
                                    // check the neighbor's vertices also,
                                    // which one if better: slab and petal
                                    // intersection is advised
                                    // (acute.c:1282-1283)
                                    dxFirstSuggestion = petal_slab_inter_x_first - self.vx_x(torg);
                                    dyFirstSuggestion = petal_slab_inter_y_first - self.vx_y(torg);
                                } else {
                                    // slab intersection point is further
                                    // away (acute.c:1285-1286)
                                    if test_triangle_angle(
                                        b.as_behavior(),
                                        self.vx_x(largestAngleCorner),
                                        self.vx_y(largestAngleCorner),
                                        self.vx_x(middleAngleCorner),
                                        self.vx_y(middleAngleCorner),
                                        line_inter_x,
                                        line_inter_y,
                                    ) != 0
                                    {
                                        // apply perturbation: find the
                                        // distance between circumcenter
                                        // and intersection point
                                        // (acute.c:1287-1291)
                                        d = ((line_inter_x - myCircumcenter[0])
                                            * (line_inter_x - myCircumcenter[0])
                                            + (line_inter_y - myCircumcenter[1])
                                                * (line_inter_y - myCircumcenter[1]))
                                            .sqrt();
                                        // then find the vector going from
                                        // intersection point to
                                        // circumcenter (acute.c:1292-1294)
                                        ax = myCircumcenter[0] - line_inter_x;
                                        ay = myCircumcenter[1] - line_inter_y;

                                        ax = ax / d;
                                        ay = ay / d;
                                        // now calculate the new
                                        // intersection point which is
                                        // perturbated towards the
                                        // circumcenter (acute.c:1298-1299)
                                        line_inter_x =
                                            line_inter_x + ax * pertConst * shortestEdgeDist.sqrt();
                                        line_inter_y =
                                            line_inter_y + ay * pertConst * shortestEdgeDist.sqrt();
                                        if test_triangle_angle(
                                            b.as_behavior(),
                                            self.vx_x(middleAngleCorner),
                                            self.vx_y(middleAngleCorner),
                                            self.vx_x(largestAngleCorner),
                                            self.vx_y(largestAngleCorner),
                                            line_inter_x,
                                            line_inter_y,
                                        ) != 0
                                        {
                                            // go back to circumcenter
                                            // (acute.c:1301-1303)
                                            dxFirstSuggestion = dx;
                                            dyFirstSuggestion = dy;
                                        } else {
                                            // intersection point is
                                            // suggested (acute.c:1305-1308)
                                            dxFirstSuggestion = line_inter_x - self.vx_x(torg);
                                            dyFirstSuggestion = line_inter_y - self.vx_y(torg);
                                        }
                                    } else {
                                        // we are not creating a bad
                                        // triangle: slab intersection is
                                        // advised (acute.c:1313-1316):
                                        // C assigns line_result[2]/[3] -
                                        // the pointBetweenPoints output,
                                        // not the slab intersection
                                        dxFirstSuggestion = line_result[2] - self.vx_x(torg);
                                        dyFirstSuggestion = line_result[3] - self.vx_y(torg);
                                    }
                                }
                            } else {
                                // (acute.c:1322-1324)
                                if test_triangle_angle(
                                    b.as_behavior(),
                                    self.vx_x(largestAngleCorner),
                                    self.vx_y(largestAngleCorner),
                                    self.vx_x(middleAngleCorner),
                                    self.vx_y(middleAngleCorner),
                                    inter_x,
                                    inter_y,
                                ) != 0
                                {
                                    // apply perturbation: find the
                                    // distance between circumcenter and
                                    // intersection point (acute.c:1327-1331)
                                    d = ((inter_x - myCircumcenter[0])
                                        * (inter_x - myCircumcenter[0])
                                        + (inter_y - myCircumcenter[1])
                                            * (inter_y - myCircumcenter[1]))
                                        .sqrt();
                                    // then find the vector going from
                                    // intersection point to circumcenter
                                    // (acute.c:1332-1334)
                                    ax = myCircumcenter[0] - inter_x;
                                    ay = myCircumcenter[1] - inter_y;

                                    ax = ax / d;
                                    ay = ay / d;
                                    // now calculate the new intersection
                                    // point which is perturbated towards
                                    // the circumcenter (acute.c:1338-1339)
                                    inter_x = inter_x + ax * pertConst * shortestEdgeDist.sqrt();
                                    inter_y = inter_y + ay * pertConst * shortestEdgeDist.sqrt();
                                    if test_triangle_angle(
                                        b.as_behavior(),
                                        self.vx_x(middleAngleCorner),
                                        self.vx_y(middleAngleCorner),
                                        self.vx_x(largestAngleCorner),
                                        self.vx_y(largestAngleCorner),
                                        inter_x,
                                        inter_y,
                                    ) != 0
                                    {
                                        // go back to circumcenter
                                        // (acute.c:1341-1343)
                                        dxFirstSuggestion = dx;
                                        dyFirstSuggestion = dy;
                                    } else {
                                        // intersection point is suggested
                                        // (acute.c:1345-1350)
                                        dxFirstSuggestion = inter_x - self.vx_x(torg);
                                        dyFirstSuggestion = inter_y - self.vx_y(torg);
                                    }
                                } else {
                                    // intersection point is suggested
                                    // (acute.c:1353-1356)
                                    dxFirstSuggestion = inter_x - self.vx_x(torg);
                                    dyFirstSuggestion = inter_y - self.vx_y(torg);
                                }
                            }
                        }
                        // if it is an acute triangle, check if it is a
                        // good enough location: for acute triangle case,
                        // we need to check if it is ok to use either of
                        // them (acute.c:1361-1373)
                        if (self.vx_x(smallestAngleCorner) - myCircumcenter[0])
                            * (self.vx_x(smallestAngleCorner) - myCircumcenter[0])
                            + (self.vx_y(smallestAngleCorner) - myCircumcenter[1])
                                * (self.vx_y(smallestAngleCorner) - myCircumcenter[1])
                            > lengthConst
                                * ((self.vx_x(smallestAngleCorner)
                                    - (dxFirstSuggestion + self.vx_x(torg)))
                                    * (self.vx_x(smallestAngleCorner)
                                        - (dxFirstSuggestion + self.vx_x(torg)))
                                    + (self.vx_y(smallestAngleCorner)
                                        - (dyFirstSuggestion + self.vx_y(torg)))
                                        * (self.vx_y(smallestAngleCorner)
                                            - (dyFirstSuggestion + self.vx_y(torg))))
                        {
                            // use circumcenter (acute.c:1370-1372)
                            dxFirstSuggestion = dx;
                            dyFirstSuggestion = dy;
                        } // else we stick on what we have found
                    } // intersection point

                    // if it is on the boundary, meaning no neighbor
                    // triangle in this direction, try other direction
                    // (acute.c:1374)
                }

                // DO THE SAME THING FOR THE OTHER DIRECTION: find the third
                // point of the neighbor triangle (acute.c:1378-1381)
                neighborNotFound_second = self.get_neighbors_vertex(
                    badotri,
                    self.vx_x(largestAngleCorner),
                    self.vx_y(largestAngleCorner),
                    self.vx_x(smallestAngleCorner),
                    self.vx_y(smallestAngleCorner),
                    &mut thirdPoint,
                    &mut neighborotri,
                );
                // find the circumcenter of the neighbor triangle: if we
                // cannot find any appropriate suggestion, we use
                // circumcenter (acute.c:1386-1387)
                dxSecondSuggestion = dx;
                dySecondSuggestion = dy;
                // choose the correct intersection point: calculate middle
                // point of the longest edge(bisector) (the variable is C's
                // xMidOfMiddleEdge, acute.c:1388-1389)
                xMidOfMiddleEdge =
                    (self.vx_x(largestAngleCorner) + self.vx_x(smallestAngleCorner)) / 2.0;
                yMidOfMiddleEdge =
                    (self.vx_y(largestAngleCorner) + self.vx_y(smallestAngleCorner)) / 2.0;
                // if there is a neighbor triangle (acute.c:1390-1391)
                if neighborNotFound_second == 0 {
                    neighborvertex_1 = self.org(neighborotri);
                    neighborvertex_2 = self.dest(neighborotri);
                    neighborvertex_3 = self.apex(neighborotri);
                    // now calculate neighbor's circumcenter which is the
                    // voronoi site (acute.c:1394-1395)
                    let (nc_x, nc_y, _xi_tmp, _eta_tmp) = self.find_circumcenter(
                        b,
                        self.vertex_coords(neighborvertex_1),
                        self.vertex_coords(neighborvertex_2),
                        self.vertex_coords(neighborvertex_3),
                        false,
                    );
                    neighborCircumcenter[0] = nc_x;
                    neighborCircumcenter[1] = nc_y;
                    // compute petal and Voronoi edge intersection: in
                    // order to avoid degenerate cases, we need to do a
                    // vector based calculation for line (acute.c:1398-1403)
                    vector_x = self.vx_y(largestAngleCorner) - self.vx_y(smallestAngleCorner); // (-y, x)
                    vector_y = self.vx_x(smallestAngleCorner) - self.vx_x(largestAngleCorner);
                    vector_x = myCircumcenter[0] + vector_x;
                    vector_y = myCircumcenter[1] + vector_y;

                    // by intersecting bisectors you will end up with the
                    // one you want to walk on; then this line and circle
                    // should be intersected (acute.c:1404-1408)
                    circle_line_intersection(
                        myCircumcenter[0],
                        myCircumcenter[1],
                        vector_x,
                        vector_y,
                        xPetalCtr,
                        yPetalCtr,
                        petalRadius,
                        &mut p,
                    );
                    // we need to find correct intersection point, since
                    // line intersects circle twice; this direction is
                    // always ACUTE (acute.c:1409-1413)
                    isCorrect = choose_correct_point(
                        xMidOfMiddleEdge,
                        yMidOfMiddleEdge,
                        p[3],
                        p[4],
                        myCircumcenter[0],
                        myCircumcenter[1],
                        0, // (isObtuse+1)%2
                    );
                    // make sure which point is the correct one to be
                    // considered (acute.c:1415-1422)
                    if isCorrect == 1 {
                        inter_x = p[3];
                        inter_y = p[4];
                    } else {
                        inter_x = p[1];
                        inter_y = p[2];
                    }

                    // calculate the intersection of angle lines and Voronoi:
                    // for slab calculation (acute.c:1424-1426)
                    linepnt1_x = self.vx_x(largestAngleCorner);
                    linepnt1_y = self.vx_y(largestAngleCorner);
                    // C: line_vector_x = middleAngleCorner[0] -
                    // largestAngleCorner[0]; line_vector_y =
                    // middleAngleCorner[1] - largestAngleCorner[1];
                    // (acute.c:1428-1429): both stores are dead in C - the
                    // lineLineIntersection below reads vector_x/vector_y
                    // and nothing reads line_vector afterwards - and are
                    // dropped (D27, the D19/D24 dead-store rule).
                    linepnt2_x = petal_slab_inter_x_second;
                    linepnt2_y = petal_slab_inter_y_second;
                    // now calculate the intersection of two lines: lines
                    // are given with a point and a vector respectively
                    // (acute.c:1434)
                    line_line_intersection(
                        myCircumcenter[0],
                        myCircumcenter[1],
                        vector_x,
                        vector_y,
                        linepnt1_x,
                        linepnt1_y,
                        linepnt2_x,
                        linepnt2_y,
                        &mut line_p,
                    );
                    // check if there is a suitable intersection
                    // (acute.c:1435-1438): C's else arm (acute.c:1439-1445)
                    // is the _DEBUG printf pair, compiled out of the
                    // pinned oracle build
                    if line_p[0] > 0.0 {
                        line_inter_x = line_p[1];
                        line_inter_y = line_p[2];
                    }
                    // check if there is a Voronoi vertex between before
                    // intersection: check if the voronoi vertex is between
                    // the intersection and circumcenter (acute.c:1447-1450)
                    point_between_points(
                        inter_x,
                        inter_y,
                        myCircumcenter[0],
                        myCircumcenter[1],
                        neighborCircumcenter[0],
                        neighborCircumcenter[1],
                        &mut voronoiOrInter,
                    );

                    // determine the point to be suggested (acute.c:1452)
                    if p[0] > 0.0 {
                        // there is at least one intersection point
                        // if it is between circumcenter and intersection:
                        // if it returns 1.0 this means we have a voronoi
                        // vertex within feasible region (acute.c:1453-1455)
                        if (voronoiOrInter[0] - 1.0).abs() <= COMP_CONST {
                            // now check if the line intersection is
                            // between circumcenter and voronoi
                            // (acute.c:1457-1458)
                            point_between_points(
                                voronoiOrInter[2],
                                voronoiOrInter[3],
                                myCircumcenter[0],
                                myCircumcenter[1],
                                line_inter_x,
                                line_inter_y,
                                &mut line_result,
                            );
                            // now check if we can go further by picking the
                            // slab line and petal intersection
                            // (acute.c:1459)
                            if (line_result[0] - 1.0).abs() <= COMP_CONST && line_p[0] > 0.0 {
                                // calculate the distance to the smallest
                                // angle corner; check if we create a bad
                                // triangle or not (acute.c:1460-1470)
                                if ((self.vx_x(smallestAngleCorner) - petal_slab_inter_x_second)
                                    * (self.vx_x(smallestAngleCorner) - petal_slab_inter_x_second)
                                    + (self.vx_y(smallestAngleCorner) - petal_slab_inter_y_second)
                                        * (self.vx_y(smallestAngleCorner)
                                            - petal_slab_inter_y_second)
                                    > lengthConst
                                        * ((self.vx_x(smallestAngleCorner) - line_inter_x)
                                            * (self.vx_x(smallestAngleCorner) - line_inter_x)
                                            + (self.vx_y(smallestAngleCorner) - line_inter_y)
                                                * (self.vx_y(smallestAngleCorner) - line_inter_y)))
                                    && test_triangle_angle(
                                        b.as_behavior(),
                                        self.vx_x(middleAngleCorner),
                                        self.vx_y(middleAngleCorner),
                                        self.vx_x(largestAngleCorner),
                                        self.vx_y(largestAngleCorner),
                                        petal_slab_inter_x_second,
                                        petal_slab_inter_y_second,
                                    ) != 0
                                    && self.min_distance_to_neighbor(
                                        b,
                                        petal_slab_inter_x_second,
                                        petal_slab_inter_y_second,
                                        &mut neighborotri,
                                    )? > self.min_distance_to_neighbor(
                                        b,
                                        line_inter_x,
                                        line_inter_y,
                                        &mut neighborotri,
                                    )?
                                {
                                    // check the neighbor's vertices also,
                                    // which one if better: slab and petal
                                    // intersection is advised
                                    // (acute.c:1472-1473)
                                    dxSecondSuggestion =
                                        petal_slab_inter_x_second - self.vx_x(torg);
                                    dySecondSuggestion =
                                        petal_slab_inter_y_second - self.vx_y(torg);
                                } else {
                                    // slab intersection point is further
                                    // away (acute.c:1477)
                                    if test_triangle_angle(
                                        b.as_behavior(),
                                        self.vx_x(middleAngleCorner),
                                        self.vx_y(middleAngleCorner),
                                        self.vx_x(largestAngleCorner),
                                        self.vx_y(largestAngleCorner),
                                        line_inter_x,
                                        line_inter_y,
                                    ) != 0
                                    {
                                        // apply perturbation: find the
                                        // distance between circumcenter
                                        // and intersection point
                                        // (acute.c:1480-1484)
                                        d = ((line_inter_x - myCircumcenter[0])
                                            * (line_inter_x - myCircumcenter[0])
                                            + (line_inter_y - myCircumcenter[1])
                                                * (line_inter_y - myCircumcenter[1]))
                                            .sqrt();
                                        // then find the vector going from
                                        // intersection point to
                                        // circumcenter (acute.c:1485-1487)
                                        ax = myCircumcenter[0] - line_inter_x;
                                        ay = myCircumcenter[1] - line_inter_y;

                                        ax = ax / d;
                                        ay = ay / d;
                                        // now calculate the new
                                        // intersection point which is
                                        // perturbated towards the
                                        // circumcenter (acute.c:1491-1492)
                                        line_inter_x =
                                            line_inter_x + ax * pertConst * shortestEdgeDist.sqrt();
                                        line_inter_y =
                                            line_inter_y + ay * pertConst * shortestEdgeDist.sqrt();
                                        if test_triangle_angle(
                                            b.as_behavior(),
                                            self.vx_x(middleAngleCorner),
                                            self.vx_y(middleAngleCorner),
                                            self.vx_x(largestAngleCorner),
                                            self.vx_y(largestAngleCorner),
                                            line_inter_x,
                                            line_inter_y,
                                        ) != 0
                                        {
                                            // go back to circumcenter
                                            // (acute.c:1494-1496)
                                            dxSecondSuggestion = dx;
                                            dySecondSuggestion = dy;
                                        } else {
                                            // intersection point is
                                            // suggested (acute.c:1498-1500)
                                            dxSecondSuggestion = line_inter_x - self.vx_x(torg);
                                            dySecondSuggestion = line_inter_y - self.vx_y(torg);
                                        }
                                    } else {
                                        // we are not creating a bad
                                        // triangle: slab intersection is
                                        // advised (acute.c:1505-1508):
                                        // C assigns line_result[2]/[3] -
                                        // the pointBetweenPoints output,
                                        // not the slab intersection
                                        dxSecondSuggestion = line_result[2] - self.vx_x(torg);
                                        dySecondSuggestion = line_result[3] - self.vx_y(torg);
                                    }
                                }
                            } else {
                                // NOW APPLY A BREADTH-FIRST SEARCH ON THE
                                // VORONOI (acute.c:1513-1526)
                                if test_triangle_angle(
                                    b.as_behavior(),
                                    self.vx_x(middleAngleCorner),
                                    self.vx_y(middleAngleCorner),
                                    self.vx_x(largestAngleCorner),
                                    self.vx_y(largestAngleCorner),
                                    neighborCircumcenter[0],
                                    neighborCircumcenter[1],
                                ) != 0
                                {
                                    dxSecondSuggestion = dx;
                                    dySecondSuggestion = dy;
                                } else {
                                    dxSecondSuggestion = voronoiOrInter[2] - self.vx_x(torg);
                                    dySecondSuggestion = voronoiOrInter[3] - self.vx_y(torg);
                                }
                            }
                        } else {
                            // there is no voronoi vertex between
                            // intersection point and circumcenter
                            // (acute.c:1528-1531)
                            point_between_points(
                                inter_x,
                                inter_y,
                                myCircumcenter[0],
                                myCircumcenter[1],
                                line_inter_x,
                                line_inter_y,
                                &mut line_result,
                            );
                            // check if we can go further by picking the
                            // slab line and petal intersection
                            // (acute.c:1532)
                            if (line_result[0] - 1.0).abs() <= COMP_CONST && line_p[0] > 0.0 {
                                // calculate the distance to the smallest
                                // angle corner; check if we create a bad
                                // triangle or not (acute.c:1533-1542)
                                if ((self.vx_x(smallestAngleCorner) - petal_slab_inter_x_second)
                                    * (self.vx_x(smallestAngleCorner) - petal_slab_inter_x_second)
                                    + (self.vx_y(smallestAngleCorner) - petal_slab_inter_y_second)
                                        * (self.vx_y(smallestAngleCorner)
                                            - petal_slab_inter_y_second)
                                    > lengthConst
                                        * ((self.vx_x(smallestAngleCorner) - line_inter_x)
                                            * (self.vx_x(smallestAngleCorner) - line_inter_x)
                                            + (self.vx_y(smallestAngleCorner) - line_inter_y)
                                                * (self.vx_y(smallestAngleCorner) - line_inter_y)))
                                    && test_triangle_angle(
                                        b.as_behavior(),
                                        self.vx_x(middleAngleCorner),
                                        self.vx_y(middleAngleCorner),
                                        self.vx_x(largestAngleCorner),
                                        self.vx_y(largestAngleCorner),
                                        petal_slab_inter_x_second,
                                        petal_slab_inter_y_second,
                                    ) != 0
                                    && self.min_distance_to_neighbor(
                                        b,
                                        petal_slab_inter_x_second,
                                        petal_slab_inter_y_second,
                                        &mut neighborotri,
                                    )? > self.min_distance_to_neighbor(
                                        b,
                                        line_inter_x,
                                        line_inter_y,
                                        &mut neighborotri,
                                    )?
                                {
                                    // check the neighbor's vertices also,
                                    // which one if better: slab and petal
                                    // intersection is advised
                                    // (acute.c:1544-1545)
                                    dxSecondSuggestion =
                                        petal_slab_inter_x_second - self.vx_x(torg);
                                    dySecondSuggestion =
                                        petal_slab_inter_y_second - self.vx_y(torg);
                                } else {
                                    // slab intersection point is further
                                    // away (acute.c:1548)
                                    if test_triangle_angle(
                                        b.as_behavior(),
                                        self.vx_x(largestAngleCorner),
                                        self.vx_y(largestAngleCorner),
                                        self.vx_x(middleAngleCorner),
                                        self.vx_y(middleAngleCorner),
                                        line_inter_x,
                                        line_inter_y,
                                    ) != 0
                                    {
                                        // apply perturbation: find the
                                        // distance between circumcenter
                                        // and intersection point
                                        // (acute.c:1551-1555)
                                        d = ((line_inter_x - myCircumcenter[0])
                                            * (line_inter_x - myCircumcenter[0])
                                            + (line_inter_y - myCircumcenter[1])
                                                * (line_inter_y - myCircumcenter[1]))
                                            .sqrt();
                                        // then find the vector going from
                                        // intersection point to
                                        // circumcenter (acute.c:1556-1558)
                                        ax = myCircumcenter[0] - line_inter_x;
                                        ay = myCircumcenter[1] - line_inter_y;

                                        ax = ax / d;
                                        ay = ay / d;
                                        // now calculate the new
                                        // intersection point which is
                                        // perturbated towards the
                                        // circumcenter (acute.c:1562-1563)
                                        line_inter_x =
                                            line_inter_x + ax * pertConst * shortestEdgeDist.sqrt();
                                        line_inter_y =
                                            line_inter_y + ay * pertConst * shortestEdgeDist.sqrt();
                                        if test_triangle_angle(
                                            b.as_behavior(),
                                            self.vx_x(middleAngleCorner),
                                            self.vx_y(middleAngleCorner),
                                            self.vx_x(largestAngleCorner),
                                            self.vx_y(largestAngleCorner),
                                            line_inter_x,
                                            line_inter_y,
                                        ) != 0
                                        {
                                            // go back to circumcenter
                                            // (acute.c:1565-1567)
                                            dxSecondSuggestion = dx;
                                            dySecondSuggestion = dy;
                                        } else {
                                            // intersection point is
                                            // suggested (acute.c:1569-1570)
                                            dxSecondSuggestion = line_inter_x - self.vx_x(torg);
                                            dySecondSuggestion = line_inter_y - self.vx_y(torg);
                                        }
                                    } else {
                                        // we are not creating a bad
                                        // triangle: slab intersection is
                                        // advised (acute.c:1575-1578):
                                        // C assigns line_result[2]/[3] -
                                        // the pointBetweenPoints output,
                                        // not the slab intersection
                                        dxSecondSuggestion = line_result[2] - self.vx_x(torg);
                                        dySecondSuggestion = line_result[3] - self.vx_y(torg);
                                    }
                                }
                            } else {
                                // (acute.c:1584-1585): C tests the middle
                                // corner first here, where the first
                                // direction's counterpart tests the
                                // largest corner first (acute.c:1324)
                                if test_triangle_angle(
                                    b.as_behavior(),
                                    self.vx_x(middleAngleCorner),
                                    self.vx_y(middleAngleCorner),
                                    self.vx_x(largestAngleCorner),
                                    self.vx_y(largestAngleCorner),
                                    inter_x,
                                    inter_y,
                                ) != 0
                                {
                                    // apply perturbation: find the
                                    // distance between circumcenter and
                                    // intersection point (acute.c:1589-1593)
                                    d = ((inter_x - myCircumcenter[0])
                                        * (inter_x - myCircumcenter[0])
                                        + (inter_y - myCircumcenter[1])
                                            * (inter_y - myCircumcenter[1]))
                                        .sqrt();
                                    // then find the vector going from
                                    // intersection point to circumcenter
                                    // (acute.c:1594-1596)
                                    ax = myCircumcenter[0] - inter_x;
                                    ay = myCircumcenter[1] - inter_y;

                                    ax = ax / d;
                                    ay = ay / d;
                                    // now calculate the new intersection
                                    // point which is perturbated towards
                                    // the circumcenter (acute.c:1600-1601)
                                    inter_x = inter_x + ax * pertConst * shortestEdgeDist.sqrt();
                                    inter_y = inter_y + ay * pertConst * shortestEdgeDist.sqrt();
                                    if test_triangle_angle(
                                        b.as_behavior(),
                                        self.vx_x(middleAngleCorner),
                                        self.vx_y(middleAngleCorner),
                                        self.vx_x(largestAngleCorner),
                                        self.vx_y(largestAngleCorner),
                                        inter_x,
                                        inter_y,
                                    ) != 0
                                    {
                                        // go back to circumcenter
                                        // (acute.c:1603-1605)
                                        dxSecondSuggestion = dx;
                                        dySecondSuggestion = dy;
                                    } else {
                                        // intersection point is suggested
                                        // (acute.c:1607-1609)
                                        dxSecondSuggestion = inter_x - self.vx_x(torg);
                                        dySecondSuggestion = inter_y - self.vx_y(torg);
                                    }
                                } else {
                                    // intersection point is suggested
                                    // (acute.c:1612-1616)
                                    dxSecondSuggestion = inter_x - self.vx_x(torg);
                                    dySecondSuggestion = inter_y - self.vx_y(torg);
                                }
                            }
                        }
                        // if it is an acute triangle, check if it is a
                        // good enough location: for acute triangle case,
                        // we need to check if it is ok to use either of
                        // them (acute.c:1622-1634)
                        if (self.vx_x(smallestAngleCorner) - myCircumcenter[0])
                            * (self.vx_x(smallestAngleCorner) - myCircumcenter[0])
                            + (self.vx_y(smallestAngleCorner) - myCircumcenter[1])
                                * (self.vx_y(smallestAngleCorner) - myCircumcenter[1])
                            > lengthConst
                                * ((self.vx_x(smallestAngleCorner)
                                    - (dxSecondSuggestion + self.vx_x(torg)))
                                    * (self.vx_x(smallestAngleCorner)
                                        - (dxSecondSuggestion + self.vx_x(torg)))
                                    + (self.vx_y(smallestAngleCorner)
                                        - (dySecondSuggestion + self.vx_y(torg)))
                                        * (self.vx_y(smallestAngleCorner)
                                            - (dySecondSuggestion + self.vx_y(torg))))
                        {
                            // use circumcenter (acute.c:1631-1633)
                            dxSecondSuggestion = dx;
                            dySecondSuggestion = dy;
                        } // else we stick on what we have found
                    } // intersection point

                    // if it is on the boundary, meaning no neighbor
                    // triangle in this direction, then just use
                    // circumcenter (acute.c:1635)
                }
                if isObtuse == 1 {
                    // obtuse: check if the other direction works
                    // (acute.c:1637-1638)
                    if neighborNotFound_first == 1 && neighborNotFound_second == 1 {
                        // both directions are on the boundary: compare the
                        // two edge-midpoint distances (acute.c:1638-1655)
                        if justAcute
                            * ((self.vx_x(smallestAngleCorner) - xMidOfMiddleEdge)
                                * (self.vx_x(smallestAngleCorner) - xMidOfMiddleEdge)
                                + (self.vx_y(smallestAngleCorner) - yMidOfMiddleEdge)
                                    * (self.vx_y(smallestAngleCorner) - yMidOfMiddleEdge))
                            > (self.vx_x(smallestAngleCorner) - xMidOfLongestEdge)
                                * (self.vx_x(smallestAngleCorner) - xMidOfLongestEdge)
                                + (self.vx_y(smallestAngleCorner) - yMidOfLongestEdge)
                                    * (self.vx_y(smallestAngleCorner) - yMidOfLongestEdge)
                        {
                            dx = dxSecondSuggestion;
                            dy = dySecondSuggestion;
                        } else {
                            dx = dxFirstSuggestion;
                            dy = dyFirstSuggestion;
                        }
                    } else if neighborNotFound_first == 1 {
                        // the first direction is on the boundary
                        // (acute.c:1656-1673)
                        if justAcute
                            * ((self.vx_x(smallestAngleCorner)
                                - (dxSecondSuggestion + self.vx_x(torg)))
                                * (self.vx_x(smallestAngleCorner)
                                    - (dxSecondSuggestion + self.vx_x(torg)))
                                + (self.vx_y(smallestAngleCorner)
                                    - (dySecondSuggestion + self.vx_y(torg)))
                                    * (self.vx_y(smallestAngleCorner)
                                        - (dySecondSuggestion + self.vx_y(torg))))
                            > (self.vx_x(smallestAngleCorner) - xMidOfLongestEdge)
                                * (self.vx_x(smallestAngleCorner) - xMidOfLongestEdge)
                                + (self.vx_y(smallestAngleCorner) - yMidOfLongestEdge)
                                    * (self.vx_y(smallestAngleCorner) - yMidOfLongestEdge)
                        {
                            dx = dxSecondSuggestion;
                            dy = dySecondSuggestion;
                        } else {
                            dx = dxFirstSuggestion;
                            dy = dyFirstSuggestion;
                        }
                    } else if neighborNotFound_second == 1 {
                        // the second direction is on the boundary
                        // (acute.c:1674-1691)
                        if justAcute
                            * ((self.vx_x(smallestAngleCorner) - xMidOfMiddleEdge)
                                * (self.vx_x(smallestAngleCorner) - xMidOfMiddleEdge)
                                + (self.vx_y(smallestAngleCorner) - yMidOfMiddleEdge)
                                    * (self.vx_y(smallestAngleCorner) - yMidOfMiddleEdge))
                            > (self.vx_x(smallestAngleCorner)
                                - (dxFirstSuggestion + self.vx_x(torg)))
                                * (self.vx_x(smallestAngleCorner)
                                    - (dxFirstSuggestion + self.vx_x(torg)))
                                + (self.vx_y(smallestAngleCorner)
                                    - (dyFirstSuggestion + self.vx_y(torg)))
                                    * (self.vx_y(smallestAngleCorner)
                                        - (dyFirstSuggestion + self.vx_y(torg)))
                        {
                            dx = dxSecondSuggestion;
                            dy = dySecondSuggestion;
                        } else {
                            dx = dxFirstSuggestion;
                            dy = dyFirstSuggestion;
                        }
                    } else {
                        // both directions have neighbors: compare the two
                        // suggestions (acute.c:1692-1709)
                        if justAcute
                            * ((self.vx_x(smallestAngleCorner)
                                - (dxSecondSuggestion + self.vx_x(torg)))
                                * (self.vx_x(smallestAngleCorner)
                                    - (dxSecondSuggestion + self.vx_x(torg)))
                                + (self.vx_y(smallestAngleCorner)
                                    - (dySecondSuggestion + self.vx_y(torg)))
                                    * (self.vx_y(smallestAngleCorner)
                                        - (dySecondSuggestion + self.vx_y(torg))))
                            > (self.vx_x(smallestAngleCorner)
                                - (dxFirstSuggestion + self.vx_x(torg)))
                                * (self.vx_x(smallestAngleCorner)
                                    - (dxFirstSuggestion + self.vx_x(torg)))
                                + (self.vx_y(smallestAngleCorner)
                                    - (dyFirstSuggestion + self.vx_y(torg)))
                                    * (self.vx_y(smallestAngleCorner)
                                        - (dyFirstSuggestion + self.vx_y(torg)))
                        {
                            dx = dxSecondSuggestion;
                            dy = dySecondSuggestion;
                        } else {
                            dx = dxFirstSuggestion;
                            dy = dyFirstSuggestion;
                        }
                    }
                } else {
                    // acute : consider other direction (acute.c:1712-1785):
                    // C carries the four subcases verbatim from the
                    // obtuse arm above (acute.c:1638-1709)
                    if neighborNotFound_first == 1 && neighborNotFound_second == 1 {
                        // both directions are on the boundary
                        // (acute.c:1713-1730)
                        if justAcute
                            * ((self.vx_x(smallestAngleCorner) - xMidOfMiddleEdge)
                                * (self.vx_x(smallestAngleCorner) - xMidOfMiddleEdge)
                                + (self.vx_y(smallestAngleCorner) - yMidOfMiddleEdge)
                                    * (self.vx_y(smallestAngleCorner) - yMidOfMiddleEdge))
                            > (self.vx_x(smallestAngleCorner) - xMidOfLongestEdge)
                                * (self.vx_x(smallestAngleCorner) - xMidOfLongestEdge)
                                + (self.vx_y(smallestAngleCorner) - yMidOfLongestEdge)
                                    * (self.vx_y(smallestAngleCorner) - yMidOfLongestEdge)
                        {
                            dx = dxSecondSuggestion;
                            dy = dySecondSuggestion;
                        } else {
                            dx = dxFirstSuggestion;
                            dy = dyFirstSuggestion;
                        }
                    } else if neighborNotFound_first == 1 {
                        // the first direction is on the boundary
                        // (acute.c:1731-1748)
                        if justAcute
                            * ((self.vx_x(smallestAngleCorner)
                                - (dxSecondSuggestion + self.vx_x(torg)))
                                * (self.vx_x(smallestAngleCorner)
                                    - (dxSecondSuggestion + self.vx_x(torg)))
                                + (self.vx_y(smallestAngleCorner)
                                    - (dySecondSuggestion + self.vx_y(torg)))
                                    * (self.vx_y(smallestAngleCorner)
                                        - (dySecondSuggestion + self.vx_y(torg))))
                            > (self.vx_x(smallestAngleCorner) - xMidOfLongestEdge)
                                * (self.vx_x(smallestAngleCorner) - xMidOfLongestEdge)
                                + (self.vx_y(smallestAngleCorner) - yMidOfLongestEdge)
                                    * (self.vx_y(smallestAngleCorner) - yMidOfLongestEdge)
                        {
                            dx = dxSecondSuggestion;
                            dy = dySecondSuggestion;
                        } else {
                            dx = dxFirstSuggestion;
                            dy = dyFirstSuggestion;
                        }
                    } else if neighborNotFound_second == 1 {
                        // the second direction is on the boundary
                        // (acute.c:1749-1766)
                        if justAcute
                            * ((self.vx_x(smallestAngleCorner) - xMidOfMiddleEdge)
                                * (self.vx_x(smallestAngleCorner) - xMidOfMiddleEdge)
                                + (self.vx_y(smallestAngleCorner) - yMidOfMiddleEdge)
                                    * (self.vx_y(smallestAngleCorner) - yMidOfMiddleEdge))
                            > (self.vx_x(smallestAngleCorner)
                                - (dxFirstSuggestion + self.vx_x(torg)))
                                * (self.vx_x(smallestAngleCorner)
                                    - (dxFirstSuggestion + self.vx_x(torg)))
                                + (self.vx_y(smallestAngleCorner)
                                    - (dyFirstSuggestion + self.vx_y(torg)))
                                    * (self.vx_y(smallestAngleCorner)
                                        - (dyFirstSuggestion + self.vx_y(torg)))
                        {
                            dx = dxSecondSuggestion;
                            dy = dySecondSuggestion;
                        } else {
                            dx = dxFirstSuggestion;
                            dy = dyFirstSuggestion;
                        }
                    } else {
                        // both directions have neighbors (acute.c:1767-1784)
                        if justAcute
                            * ((self.vx_x(smallestAngleCorner)
                                - (dxSecondSuggestion + self.vx_x(torg)))
                                * (self.vx_x(smallestAngleCorner)
                                    - (dxSecondSuggestion + self.vx_x(torg)))
                                + (self.vx_y(smallestAngleCorner)
                                    - (dySecondSuggestion + self.vx_y(torg)))
                                    * (self.vx_y(smallestAngleCorner)
                                        - (dySecondSuggestion + self.vx_y(torg))))
                            > (self.vx_x(smallestAngleCorner)
                                - (dxFirstSuggestion + self.vx_x(torg)))
                                * (self.vx_x(smallestAngleCorner)
                                    - (dxFirstSuggestion + self.vx_x(torg)))
                                + (self.vx_y(smallestAngleCorner)
                                    - (dyFirstSuggestion + self.vx_y(torg)))
                                    * (self.vx_y(smallestAngleCorner)
                                        - (dyFirstSuggestion + self.vx_y(torg)))
                        {
                            dx = dxSecondSuggestion;
                            dy = dySecondSuggestion;
                        } else {
                            dx = dxFirstSuggestion;
                            dy = dyFirstSuggestion;
                        }
                    }
                } // end if obtuse
            } // end of relocation (acute.c:1788)
        } // end of almostGood (acute.c:1789)

        if relocated <= 0 {
            // (acute.c:1791-1793)
            self.set_vx_x(circumcenter, self.vx_x(torg) + dx);
            self.set_vx_y(circumcenter, self.vx_y(torg) + dy);
        } else {
            // (acute.c:1795-1796)
            self.set_vx_x(circumcenter, origin_x + dx);
            self.set_vx_y(circumcenter, origin_y + dy);
        }

        // (acute.c:1798-1799)
        let xi = (yao * dx - xao * dy) * (2.0 * denominator);
        let eta = (xdo * dy - ydo * dx) * (2.0 * denominator);

        Ok((xi, eta))
    } // end of findNewSPLocationWithMaxAngle() (acute.c:1801)

    // ---------------------------------------------------------------------

    /// C: doSmoothing (acute.c:1858-2035; banner at acute.c:1852-1857:
    /// "returns 1,2 or 3 if smoothing will work, 0 otherwise; also
    /// returns the new location for the point, if somothing is possible").
    /// Given a bad triangle (badotri, torg/tdest/tapex its vertices), try
    /// to relocate each of the three vertices into the feasible region of
    /// its star: returns 1, 2 or 3 (which vertex to relocate: origin,
    /// destination, apex) with the suggested location in newloc, or 0
    /// when nothing was found. A relocation only becomes a possibility
    /// when the vertex is a free vertex (C's vertextype == 2 tests at
    /// acute.c:1916, 1957, 2000; the port reads the FREEVERTEX constant
    /// through the vx_type chokepoint).
    ///
    /// Its only C callers are the findNewSPLocation variants (acute.c:397,
    /// 1019), landed with stage-1 acute C (#43).
    ///
    /// C's aliasing (acute.c:1877-1879: points_p = m->acute_mem->points_p
    /// and the like, alongside the mesh reads of the star walk and the
    /// pool-carrying wedge calls) mirrors as a scoped move (D23): the pool
    /// leaves the mesh for the duration of the body (the field holds
    /// AcutePool::empty()), the three points buffers leave the pool, and
    /// everything is restored in reverse order after the body; C's early
    /// returns (acute.c:2013, 2019, 2025, 2032, 2034) become breaks out
    /// of a labeled block so the restore runs on every path.
    #[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:1858)
    #[allow(clippy::too_many_arguments)] // C-parity: the seven-parameter C
    // signature (acute.c:1858-1863)
    #[allow(clippy::float_cmp)] // C-parity: b->maxangle == 0.0 verbatim
                                // (acute.c:1909, 1949, 1990)
    pub(crate) fn do_smoothing(
        &mut self,
        b: &PhaseBehavior,
        badotri: Otri,
        torg: u32,
        tdest: u32,
        tapex: u32,
        newloc: &mut [f64],
    ) -> i32 {
        // C: int numpoints_p = 0; ... (acute.c:1865-1867): keeps the
        // number of points in a star of point p, q, r. C's = 0
        // initializers are dead stores (the matching getStarPoints try
        // reassigns each before its first read) and are dropped (D24).
        let numpoints_p;
        let numpoints_q;
        let numpoints_r;
        // C: REAL possibilities[6]; (acute.c:1868): there can be more than
        // one possibilities. C leaves the array indeterminate; every read
        // slot was written by the matching try before its flag branch can
        // read it, so the zero fill is unobservable (D24).
        let mut possibilities = [0.0f64; 6];
        // C: int num_pos = 0; (acute.c:1869): number of possibilities.
        let mut num_pos = 0;
        // C: int flag1 = 0, flag2 = 0, flag3 = 0; (acute.c:1870)
        let mut flag1 = 0;
        let mut flag2 = 0;
        let mut flag3 = 0;
        // C: int newLocFound = 0; (acute.c:1871). C's = 0 initializer
        // is a dead store (reassigned on every path before the first
        // read) and is dropped (D24).
        let mut newLocFound;

        // C: points_p = m->acute_mem->points_p; points_q = ...;
        // points_r = ...; (acute.c:1877-1879). The scoped pool move (D23):
        // C's local pointers alias the mesh-owned buffers; the zero-unsafe
        // mirror owns them for the duration of the body and gives them
        // back below.
        let mut pool = std::mem::replace(self.scratch_acute(), AcutePool::empty());
        let mut points_p = std::mem::take(&mut pool.points_p);
        let mut points_q = std::mem::take(&mut pool.points_q);
        let mut points_r = std::mem::take(&mut pool.points_r);

        // C's returns leave through the labeled block so the reverse-order
        // restore runs on every path (D23).
        let result = 'smoothing: {
            /*********************** TRY TO RELOCATE POINT "p" *************************/
            // get the surrounding points of p, so this gives us the triangles
            numpoints_p = self.get_star_points(badotri, torg, tdest, tapex, 1, &mut points_p);
            // INTERSECTION OF PETALS
            // first check whether the star angles are appropriate for relocation
            if numpoints_p != 0 && polygon_angles(b.as_behavior(), numpoints_p, &points_p) == 0 {
                if b.maxangle == 0.0 {
                    newLocFound = get_wedge_intersection_without_max_angle(
                        &mut pool,
                        b.as_behavior(),
                        numpoints_p,
                        &points_p,
                        newloc,
                    );
                } else {
                    newLocFound = get_wedge_intersection_with_max_angle(
                        &mut pool,
                        b.as_behavior(),
                        numpoints_p,
                        &points_p,
                        newloc,
                    );
                }
                // make sure the relocated point is a free vertex
                if newLocFound != 0 && self.vx_type(torg) == FREE_VERTEX {
                    possibilities[0] = newloc[0]; // something found
                    possibilities[1] = newloc[1];
                    num_pos += 1; // increase the number of possibilities
                    flag1 = 1;
                }
            }

            /*********************** TRY TO RELOCATE POINT "q" *************************/
            // get the surrounding points of q, so this gives us the triangles
            numpoints_q = self.get_star_points(badotri, torg, tdest, tapex, 2, &mut points_q);
            // INTERSECTION OF PETALS
            // first check whether the star angles are appropriate for relocation
            if numpoints_q != 0 && polygon_angles(b.as_behavior(), numpoints_q, &points_q) == 0 {
                if b.maxangle == 0.0 {
                    newLocFound = get_wedge_intersection_without_max_angle(
                        &mut pool,
                        b.as_behavior(),
                        numpoints_q,
                        &points_q,
                        newloc,
                    );
                } else {
                    newLocFound = get_wedge_intersection_with_max_angle(
                        &mut pool,
                        b.as_behavior(),
                        numpoints_q,
                        &points_q,
                        newloc,
                    );
                }
                // make sure the relocated point is a free vertex
                if newLocFound != 0 && self.vx_type(tdest) == FREE_VERTEX {
                    possibilities[2] = newloc[0]; // something found
                    possibilities[3] = newloc[1];
                    num_pos += 1; // increase the number of possibilities
                    flag2 = 2;
                }
            }

            /*********************** TRY TO RELOCATE POINT "q" *************************/
            // get the surrounding points of r, so this gives us the triangles
            // (C's third banner repeats "q" verbatim, acute.c:1966)
            numpoints_r = self.get_star_points(badotri, torg, tdest, tapex, 3, &mut points_r);
            // INTERSECTION OF PETALS
            // first check whether the star angles are appropriate for relocation
            if numpoints_r != 0 && polygon_angles(b.as_behavior(), numpoints_r, &points_r) == 0 {
                if b.maxangle == 0.0 {
                    newLocFound = get_wedge_intersection_without_max_angle(
                        &mut pool,
                        b.as_behavior(),
                        numpoints_r,
                        &points_r,
                        newloc,
                    );
                } else {
                    newLocFound = get_wedge_intersection_with_max_angle(
                        &mut pool,
                        b.as_behavior(),
                        numpoints_r,
                        &points_r,
                        newloc,
                    );
                }
                // make sure the relocated point is a free vertex
                if newLocFound != 0 && self.vx_type(tapex) == FREE_VERTEX {
                    possibilities[4] = newloc[0]; // something found
                    possibilities[5] = newloc[1];
                    num_pos += 1; // increase the number of possibilities
                    flag3 = 3;
                }
            }
            // AFTER FINISH CHECKING EVERY POSSIBILITY, CHOOSE ANY OF THE AVAILABLE ONE
            if num_pos > 0 {
                if flag1 > 0 {
                    // suggest to relocate origin
                    newloc[0] = possibilities[0];
                    newloc[1] = possibilities[1];
                    break 'smoothing flag1;
                } else {
                    if flag2 > 0 {
                        // suggest to relocate apex
                        newloc[0] = possibilities[2];
                        newloc[1] = possibilities[3];
                        break 'smoothing flag2;
                    } else {
                        // suggest to relocate destination
                        if flag3 > 0 {
                            newloc[0] = possibilities[4];
                            newloc[1] = possibilities[5];
                            break 'smoothing flag3;
                        }
                    }
                }
            } else {
                break 'smoothing 0; // could not find any good relocation
            }
            // C: return 0; (acute.c:2034): the num_pos > 0 fall-through.
            0
        };

        // The reverse-order restore of the scoped move (D23): the points
        // buffers go back into the pool, the pool back into the mesh.
        pool.points_p = points_p;
        pool.points_q = points_q;
        pool.points_r = points_r;
        *self.scratch_acute() = pool;
        result
    }

    // ---------------------------------------------------------------------

    /// C: getStarPoints (acute.c:2040-2113; banner at acute.c:2034-2039:
    /// "Given the triangulation, a triangle, three vertices of the
    /// triangle, and a specific point choice returns list of points and
    /// the number of points on the star of the given point"). Walk the
    /// ring of the chosen vertex (whichPoint 1/2/3 = the star of torg,
    /// tdest, tapex) and write it into points as REAL coordinate pairs;
    /// returns the number of ring points, or 0 when the walk hits the
    /// border (getNeighborsVertex's not-found arm). C reads the vertex
    /// coordinates through its vertex pointers (first_x = p[0] etc.,
    /// acute.c:2058-2079); the mirror reads them through the vx_real
    /// chokepoint and the ring through sym/org/dest/apex
    /// (getNeighborsVertex, acute.c:2093-2103), so the whole function is
    /// a read-only mesh walk.
    #[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:2040)
    #[allow(clippy::too_many_arguments)] // C-parity: the eight-parameter C
    // signature (acute.c:2040-2046)
    #[allow(clippy::needless_late_init)] // C-parity: struct otri tempotri
                                         // (acute.c:2048) is declared in C's block and assigned at
                                         // acute.c:2082 (tempotri = badotri)
    pub(crate) fn get_star_points(
        &mut self,
        badotri: Otri,
        p: u32,
        q: u32,
        r: u32,
        whichPoint: i32,
        points: &mut [f64],
    ) -> i32 {
        // C: struct otri neighotri; (acute.c:2047): for return value of
        // the function. Zero-init (D24): getNeighborsVertex writes it
        // before anything reads it.
        let mut neighotri = Otri {
            tri: DUMMY_TRI,
            orient: 0,
        };
        // C: struct otri tempotri; (acute.c:2048): for temporary usage.
        let mut tempotri: Otri;
        // C: REAL first_x, first_y; (acute.c:2049): keeps the first point
        // to be considered.
        let first_x: f64;
        let first_y: f64;
        // C: REAL second_x, second_y; (acute.c:2050): for determining the
        // edge we will begin.
        let mut second_x: f64;
        let mut second_y: f64;
        // C: REAL third_x, third_y; (acute.c:2051): termination.
        let third_x: f64;
        let third_y: f64;
        // C: REAL returnPoint[2]; (acute.c:2052): for keeping the returned
        // point. Zero-init (D24): the dummy assignment below (C
        // acute.c:2089) writes it before any read.
        let mut returnPoint = [0.0f64; 2];
        // C: int numvertices = 0; (acute.c:2053): for keeping number of
        // surrounding vertices.
        let mut numvertices = 0;

        // first determine which point to be used to find its neighbor triangles
        // C: switch(whichPoint){ (acute.c:2056-2081)
        match whichPoint {
            1 => {
                first_x = self.vx_x(p); // point at the center
                first_y = self.vx_y(p);
                second_x = self.vx_x(r); // second vertex of first edge to consider
                second_y = self.vx_y(r);
                third_x = self.vx_x(q); // for terminating the search
                third_y = self.vx_y(q);
            }
            2 => {
                first_x = self.vx_x(q); // point at the center
                first_y = self.vx_y(q);
                second_x = self.vx_x(p); // second vertex of first edge to consider
                second_y = self.vx_y(p);
                third_x = self.vx_x(r); // for terminating the search
                third_y = self.vx_y(r);
            }
            3 => {
                first_x = self.vx_x(r); // point at the center
                first_y = self.vx_y(r);
                second_x = self.vx_x(q); // second vertex of first edge to consider
                second_y = self.vx_y(q);
                third_x = self.vx_x(p); // for terminating the search
                third_y = self.vx_y(p);
            }
            // C's switch has no default arm (acute.c:2056-2081); the only
            // callers pass 1, 2 or 3 (acute.c:1884, 1927, 1969).
            _ => unreachable!("whichPoint is 1, 2 or 3 (acute.c:2056)"),
        }

        // C: tempotri = badotri; (acute.c:2082)
        tempotri = badotri;
        // add first point as the end of first edge
        points[numvertices as usize] = second_x;
        numvertices += 1;
        points[numvertices as usize] = second_y;
        numvertices += 1;
        // assign as dummy value
        returnPoint[0] = second_x;
        returnPoint[1] = second_y;
        // until we reach the third point of the beginning triangle
        // C: do{ ... }while( !( ... ) ); (acute.c:2091-2110)
        loop {
            // The claim-on-read guard (see mirrors.rs precise_locate):
            // bail instead of walking on dirty state.
            if self.conflict.get() {
                return 0;
            }
            // find the neighbor's third point where it is incident to given edge
            if self.get_neighbors_vertex(
                tempotri,
                first_x,
                first_y,
                second_x,
                second_y,
                &mut returnPoint,
                &mut neighotri,
            ) == 0
            {
                // go to next triangle
                tempotri = neighotri;
                // now the second point is the neighbor's third vertex
                second_x = returnPoint[0];
                second_y = returnPoint[1];
                // add a new point to the list of surrounding points
                points[numvertices as usize] = returnPoint[0];
                numvertices += 1;
                points[numvertices as usize] = returnPoint[1];
                numvertices += 1;
            } else {
                numvertices = 0;
                break;
            }
            // C: }while( !( (fabs(returnPoint[0] - third_x) <= compConst)  &&
            //     (fabs(returnPoint[1] - third_y) <= compConst) ) );
            // (acute.c:2109-2110)
            if !((returnPoint[0] - third_x).abs() <= COMP_CONST
                && (returnPoint[1] - third_y).abs() <= COMP_CONST)
            {
                continue;
            }
            break;
        }
        numvertices / 2
    }

    // ---------------------------------------------------------------------

    /// C: getNeighborsVertex (acute.c:2121-2241; banner at acute.c:2114-
    /// 2120: "Given the triangulation, a triangle, an edge represented by
    /// two points, returns the neighbor's third vertex incident to given
    /// edge also returns the pointer for this neighbor triangle; returns
    /// 1, if not found, 0 otherwise"). Checks the triangle's three
    /// neighbors for one whose corners include both wanted points: the
    /// match tests compare the neighbor's vertex coordinates against the
    /// wanted points with compConst (acute.c:2159-2184) and the
    /// degenerate-triangle check compares coordinates for equality
    /// (acute.c:2152-2154); the mirror reads through vx_real exactly at
    /// those sites. The matched flags survive across the orientation loop
    /// exactly as in C (they are loop-carried, not reset when a neighbor
    /// is nonexistent or degenerate), and the neighbor handle is written
    /// to neighotri on every path (acute.c:2238).
    #[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:2121)
    #[allow(clippy::too_many_arguments)] // C-parity: the eight-parameter C
    // signature (acute.c:2121-2124)
    #[allow(clippy::float_cmp)] // C-parity: the degenerate-triangle
                                // coordinate equality tests verbatim (acute.c:2152-2154)
    pub(crate) fn get_neighbors_vertex(
        &mut self,
        badotri: Otri,
        first_x: f64,
        first_y: f64,
        second_x: f64,
        second_y: f64,
        thirdpoint: &mut [f64],
        neighotri: &mut Otri,
    ) -> i32 {
        // C: struct otri neighbor; (acute.c:2126): keeps the neighbor
        // triangles. Zero-init (D24): the sym below writes it before any
        // read.
        let mut neighbor = Otri {
            tri: DUMMY_TRI,
            orient: 0,
        };
        // C: int notFound = 0; (acute.c:2127): boolean variable if we can
        // find that neighbor or not.
        let mut notFound = 0;

        // C: vertex neighborvertex_1 = NULL; ... (acute.c:2130-2132): for
        // keeping the vertices of the neighbor triangle. The NULL handles
        // mirror C's NULL vertex pointers; they are only read through
        // vx_real in the switch arms below, which the matching flags gate
        // (a nonzero flag pair implies the vertices were read in the same
        // orientation iteration, acute.c:2147-2149), so the NULL is never
        // dereferenced, exactly as in C.
        let mut neighborvertex_1 = NULL_ROW;
        let mut neighborvertex_2 = NULL_ROW;
        let mut neighborvertex_3 = NULL_ROW;

        // used for finding neighbor triangle
        // C: int firstVertexMatched = 0, secondVertexMatched = 0;
        // (acute.c:2135): to find the correct neighbor. Loop-carried
        // in C (not reset per iteration); the mirror keeps that.
        let mut firstVertexMatched = 0;
        let mut secondVertexMatched = 0;

        /* find neighbors */
        /* Check each of the triangle's three neighbors to find the correct one */
        // C: for (badotri.orient = 0; badotri.orient < 3; badotri.orient++)
        let mut badotri = badotri;
        badotri.orient = 0;
        while badotri.orient < 3 {
            /* Find the neighbor. */
            // C: sym(badotri, neighbor); (acute.c:2141)
            neighbor = self.sym(badotri);
            // check if it is the one we are looking for by checking the corners
            /* first check if the neighbor is nonexistent, since it can be on the border */
            if neighbor.tri != DUMMY_TRI {
                // then check if two wanted corners are also in this triangle
                /* take the vertices of the candidate neighbor */
                // C: org(neighbor, neighborvertex_1); ... (acute.c:2147-2149)
                neighborvertex_1 = self.org(neighbor);
                neighborvertex_2 = self.dest(neighbor);
                neighborvertex_3 = self.apex(neighbor);

                // check if it is really a triangle
                if (self.vx_x(neighborvertex_1) == self.vx_x(neighborvertex_2)
                    && self.vx_y(neighborvertex_1) == self.vx_y(neighborvertex_2))
                    || (self.vx_x(neighborvertex_2) == self.vx_x(neighborvertex_3)
                        && self.vx_y(neighborvertex_2) == self.vx_y(neighborvertex_3))
                    || (self.vx_x(neighborvertex_1) == self.vx_x(neighborvertex_3)
                        && self.vx_y(neighborvertex_1) == self.vx_y(neighborvertex_3))
                {
                    //printf("Two vertices are the same!!!!!!!\n");
                } else {
                    // begin searching for the correct neighbor triangle
                    firstVertexMatched = 0;
                    if (first_x - self.vx_x(neighborvertex_1)).abs() < COMP_CONST
                        && (first_y - self.vx_y(neighborvertex_1)).abs() < COMP_CONST
                    {
                        firstVertexMatched = 11; // neighbor's 1st vertex is matched to first vertex
                    } else if (first_x - self.vx_x(neighborvertex_2)).abs() < COMP_CONST
                        && (first_y - self.vx_y(neighborvertex_2)).abs() < COMP_CONST
                    {
                        firstVertexMatched = 12; // neighbor's 2nd vertex is matched to first vertex
                    } else if (first_x - self.vx_x(neighborvertex_3)).abs() < COMP_CONST
                        && (first_y - self.vx_y(neighborvertex_3)).abs() < COMP_CONST
                    {
                        firstVertexMatched = 13; // neighbor's 3rd vertex is matched to first vertex
                    }

                    secondVertexMatched = 0;
                    if (second_x - self.vx_x(neighborvertex_1)).abs() < COMP_CONST
                        && (second_y - self.vx_y(neighborvertex_1)).abs() < COMP_CONST
                    {
                        secondVertexMatched = 21; // neighbor's 1st vertex is matched to second vertex
                    } else if (second_x - self.vx_x(neighborvertex_2)).abs() < COMP_CONST
                        && (second_y - self.vx_y(neighborvertex_2)).abs() < COMP_CONST
                    {
                        secondVertexMatched = 22; // neighbor's 2nd vertex is matched to second vertex
                    } else if (second_x - self.vx_x(neighborvertex_3)).abs() < COMP_CONST
                        && (second_y - self.vx_y(neighborvertex_3)).abs() < COMP_CONST
                    {
                        secondVertexMatched = 23; // neighbor's 3rd vertex is matched to second vertex
                    }
                }
            } // if neighbor exists or not

            // C: the break test at the end of the loop body (acute.c:2193-2196)
            if (firstVertexMatched == 11
                && (secondVertexMatched == 22 || secondVertexMatched == 23))
                || (firstVertexMatched == 12
                    && (secondVertexMatched == 21 || secondVertexMatched == 23))
                || (firstVertexMatched == 13
                    && (secondVertexMatched == 21 || secondVertexMatched == 22))
            {
                break;
            }
            badotri.orient += 1;
        } // end of for loop over all orientations

        // C: switch(firstVertexMatched){ ... } (acute.c:2199-2236)
        match firstVertexMatched {
            0 => {
                notFound = 1;
            }
            11 => {
                if secondVertexMatched == 22 {
                    thirdpoint[0] = self.vx_x(neighborvertex_3);
                    thirdpoint[1] = self.vx_y(neighborvertex_3);
                } else if secondVertexMatched == 23 {
                    thirdpoint[0] = self.vx_x(neighborvertex_2);
                    thirdpoint[1] = self.vx_y(neighborvertex_2);
                } else {
                    notFound = 1;
                }
            }
            12 => {
                if secondVertexMatched == 21 {
                    thirdpoint[0] = self.vx_x(neighborvertex_3);
                    thirdpoint[1] = self.vx_y(neighborvertex_3);
                } else if secondVertexMatched == 23 {
                    thirdpoint[0] = self.vx_x(neighborvertex_1);
                    thirdpoint[1] = self.vx_y(neighborvertex_1);
                } else {
                    notFound = 1;
                }
            }
            13 => {
                if secondVertexMatched == 21 {
                    thirdpoint[0] = self.vx_x(neighborvertex_2);
                    thirdpoint[1] = self.vx_y(neighborvertex_2);
                } else if secondVertexMatched == 22 {
                    thirdpoint[0] = self.vx_x(neighborvertex_1);
                    thirdpoint[1] = self.vx_y(neighborvertex_1);
                } else {
                    notFound = 1;
                }
            }
            // C: default: if(secondVertexMatched == 0){notFound = 1;} break;
            // (acute.c:2233-2235). firstVertexMatched is 0, 11, 12 or 13
            // on every path, so the default arm is unreachable; the mirror
            // keeps the shape.
            _ => {
                if secondVertexMatched == 0 {
                    notFound = 1;
                }
            }
        }
        // pointer of the neighbor triangle
        // C: *neighotri = neighbor; (acute.c:2238)
        *neighotri = neighbor;
        // C: return notFound; (acute.c:2239)
        notFound
    }

    // ---------------------------------------------------------------------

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
        &mut self,
        b: &PhaseBehavior,
        newlocX: f64,
        newlocY: f64,
        searchtri: &mut Otri,
    ) -> Result<f64, MirFail> {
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
        let newvertex = self.vx_alloc()?;
        // C: newvertex[0] = newlocX; newvertex[1] = newlocY; (acute.c:3592-3593)
        self.set_vx_x(newvertex, newlocX);
        self.set_vx_y(newvertex, newlocY);
        /* Find the location of the vertex to be inserted.  Check if a good */
        /*   starting triangle has already been provided by the caller.     */
        /* Where are we? */
        // C: org(*searchtri, torg); dest(*searchtri, tdest); (acute.c:3604-3605)
        let torg = self.org(*searchtri);
        let tdest = self.dest(*searchtri);
        /* Check the starting triangle's vertices. */
        // C: if ((torg[0] == newvertex[0]) && (torg[1] == newvertex[1]))
        // (acute.c:3607)
        if self.vx_x(torg) == newlocX && self.vx_y(torg) == newlocY {
            // C: intersect = ONVERTEX; (acute.c:3608)
            intersect = LocateResult::OnVertex;
            // C: otricopy(*searchtri, horiz); (acute.c:3609)
            horiz = *searchtri;
        } else if self.vx_x(tdest) == newlocX && self.vx_y(tdest) == newlocY {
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
            let ahead = self.counterclockwise(
                b,
                self.vertex_coords(torg),
                self.vertex_coords(tdest),
                self.vertex_coords(newvertex),
            );
            if ahead < 0.0 {
                /* Turn around so that `searchpoint' is to the left of the */
                /*   edge specified by `searchtri'.                        */
                // C: symself(*searchtri); otricopy(*searchtri, horiz); (acute.c:3621-3622)
                self.sym_self(searchtri);
                horiz = *searchtri;
                // C: intersect = preciselocate(m, b, newvertex, &horiz, 0); (acute.c:3623)
                intersect = self.precise_locate(b, (newlocX, newlocY), &mut horiz, false);
            } else if ahead == 0.0 {
                /* Check if `searchpoint' is between `torg' and `tdest'. */
                // C: if (((torg[0] < newvertex[0]) == (newvertex[0] < tdest[0])) &&
                //     ((torg[1] < newvertex[1]) == (newvertex[1] < tdest[1])))
                // (acute.c:3626-3627)
                if (self.vx_x(torg) < newlocX) == (newlocX < self.vx_x(tdest))
                    && (self.vx_y(torg) < newlocY) == (newlocY < self.vx_y(tdest))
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
                intersect = self.precise_locate(b, (newlocX, newlocY), &mut horiz, false);
            }
        }
        // C: if(intersect == ONVERTEX || intersect == OUTSIDE){ ... }else{ ... }
        // (acute.c:3637-3658)
        if intersect == LocateResult::OnVertex || intersect == LocateResult::Outside {
            // set distance to 0
            // C: vertexdealloc(m,newvertex); return 0.0; (acute.c:3639-3640)
            self.vx_dealloc(newvertex);
            return Ok(0.0);
        } else {
            // intersect == ONEDGE || intersect == INTRIANGLE
            // find the triangle vertices
            // C: org(horiz, v1); dest(horiz, v2); apex(horiz, v3);
            // (acute.c:3643-3645)
            let v1 = self.org(horiz);
            let v2 = self.dest(horiz);
            let v3 = self.apex(horiz);
            // C: d1 = (v1[0] - newvertex[0]) * (v1[0] - newvertex[0]) + ...;
            // d2/d3 likewise (acute.c:3646-3648)
            let d1 = (self.vx_x(v1) - newlocX) * (self.vx_x(v1) - newlocX)
                + (self.vx_y(v1) - newlocY) * (self.vx_y(v1) - newlocY);
            let d2 = (self.vx_x(v2) - newlocX) * (self.vx_x(v2) - newlocX)
                + (self.vx_y(v2) - newlocY) * (self.vx_y(v2) - newlocY);
            let d3 = (self.vx_x(v3) - newlocX) * (self.vx_x(v3) - newlocX)
                + (self.vx_y(v3) - newlocY) * (self.vx_y(v3) - newlocY);
            // C: vertexdealloc(m,newvertex); (acute.c:3649)
            self.vx_dealloc(newvertex);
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
}
