use crate::acute::geometry::polygon_angles;
use crate::acute::pool::AcutePool;
use crate::acute::wedge::{
    get_wedge_intersection_with_max_angle, get_wedge_intersection_without_max_angle,
};
use crate::acute::COMP_CONST;
use crate::mesh::handles::{Otri, DUMMY_TRI, NULL_ROW};
use crate::mesh::slots::FREE_VERTEX;
use crate::mesh::Mesh;
use crate::options::Behavior;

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
    m: &mut Mesh,
    b: &Behavior,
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
    let mut pool = std::mem::replace(&mut m.acute_mem, AcutePool::empty());
    let mut points_p = std::mem::take(&mut pool.points_p);
    let mut points_q = std::mem::take(&mut pool.points_q);
    let mut points_r = std::mem::take(&mut pool.points_r);

    // C's returns leave through the labeled block so the reverse-order
    // restore runs on every path (D23).
    let result = 'smoothing: {
        /*********************** TRY TO RELOCATE POINT "p" *************************/
        // get the surrounding points of p, so this gives us the triangles
        numpoints_p = get_star_points(m, badotri, torg, tdest, tapex, 1, &mut points_p);
        // INTERSECTION OF PETALS
        // first check whether the star angles are appropriate for relocation
        if numpoints_p != 0 && polygon_angles(b, numpoints_p, &points_p) == 0 {
            if b.maxangle == 0.0 {
                newLocFound = get_wedge_intersection_without_max_angle(
                    &mut pool,
                    b,
                    numpoints_p,
                    &points_p,
                    newloc,
                );
            } else {
                newLocFound = get_wedge_intersection_with_max_angle(
                    &mut pool,
                    b,
                    numpoints_p,
                    &points_p,
                    newloc,
                );
            }
            // make sure the relocated point is a free vertex
            if newLocFound != 0 && m.vx_type(torg) == FREE_VERTEX {
                possibilities[0] = newloc[0]; // something found
                possibilities[1] = newloc[1];
                num_pos += 1; // increase the number of possibilities
                flag1 = 1;
            }
        }

        /*********************** TRY TO RELOCATE POINT "q" *************************/
        // get the surrounding points of q, so this gives us the triangles
        numpoints_q = get_star_points(m, badotri, torg, tdest, tapex, 2, &mut points_q);
        // INTERSECTION OF PETALS
        // first check whether the star angles are appropriate for relocation
        if numpoints_q != 0 && polygon_angles(b, numpoints_q, &points_q) == 0 {
            if b.maxangle == 0.0 {
                newLocFound = get_wedge_intersection_without_max_angle(
                    &mut pool,
                    b,
                    numpoints_q,
                    &points_q,
                    newloc,
                );
            } else {
                newLocFound = get_wedge_intersection_with_max_angle(
                    &mut pool,
                    b,
                    numpoints_q,
                    &points_q,
                    newloc,
                );
            }
            // make sure the relocated point is a free vertex
            if newLocFound != 0 && m.vx_type(tdest) == FREE_VERTEX {
                possibilities[2] = newloc[0]; // something found
                possibilities[3] = newloc[1];
                num_pos += 1; // increase the number of possibilities
                flag2 = 2;
            }
        }

        /*********************** TRY TO RELOCATE POINT "q" *************************/
        // get the surrounding points of r, so this gives us the triangles
        // (C's third banner repeats "q" verbatim, acute.c:1966)
        numpoints_r = get_star_points(m, badotri, torg, tdest, tapex, 3, &mut points_r);
        // INTERSECTION OF PETALS
        // first check whether the star angles are appropriate for relocation
        if numpoints_r != 0 && polygon_angles(b, numpoints_r, &points_r) == 0 {
            if b.maxangle == 0.0 {
                newLocFound = get_wedge_intersection_without_max_angle(
                    &mut pool,
                    b,
                    numpoints_r,
                    &points_r,
                    newloc,
                );
            } else {
                newLocFound = get_wedge_intersection_with_max_angle(
                    &mut pool,
                    b,
                    numpoints_r,
                    &points_r,
                    newloc,
                );
            }
            // make sure the relocated point is a free vertex
            if newLocFound != 0 && m.vx_type(tapex) == FREE_VERTEX {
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
    m.acute_mem = pool;
    result
}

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
    m: &Mesh,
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
            first_x = m.vx_x(p); // point at the center
            first_y = m.vx_y(p);
            second_x = m.vx_x(r); // second vertex of first edge to consider
            second_y = m.vx_y(r);
            third_x = m.vx_x(q); // for terminating the search
            third_y = m.vx_y(q);
        }
        2 => {
            first_x = m.vx_x(q); // point at the center
            first_y = m.vx_y(q);
            second_x = m.vx_x(p); // second vertex of first edge to consider
            second_y = m.vx_y(p);
            third_x = m.vx_x(r); // for terminating the search
            third_y = m.vx_y(r);
        }
        3 => {
            first_x = m.vx_x(r); // point at the center
            first_y = m.vx_y(r);
            second_x = m.vx_x(q); // second vertex of first edge to consider
            second_y = m.vx_y(q);
            third_x = m.vx_x(p); // for terminating the search
            third_y = m.vx_y(p);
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
        // find the neighbor's third point where it is incident to given edge
        if get_neighbors_vertex(
            m,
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
    m: &Mesh,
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
        neighbor = m.sym(badotri);
        // check if it is the one we are looking for by checking the corners
        /* first check if the neighbor is nonexistent, since it can be on the border */
        if neighbor.tri != DUMMY_TRI {
            // then check if two wanted corners are also in this triangle
            /* take the vertices of the candidate neighbor */
            // C: org(neighbor, neighborvertex_1); ... (acute.c:2147-2149)
            neighborvertex_1 = m.org(neighbor);
            neighborvertex_2 = m.dest(neighbor);
            neighborvertex_3 = m.apex(neighbor);

            // check if it is really a triangle
            if (m.vx_x(neighborvertex_1) == m.vx_x(neighborvertex_2)
                && m.vx_y(neighborvertex_1) == m.vx_y(neighborvertex_2))
                || (m.vx_x(neighborvertex_2) == m.vx_x(neighborvertex_3)
                    && m.vx_y(neighborvertex_2) == m.vx_y(neighborvertex_3))
                || (m.vx_x(neighborvertex_1) == m.vx_x(neighborvertex_3)
                    && m.vx_y(neighborvertex_1) == m.vx_y(neighborvertex_3))
            {
                //printf("Two vertices are the same!!!!!!!\n");
            } else {
                // begin searching for the correct neighbor triangle
                firstVertexMatched = 0;
                if (first_x - m.vx_x(neighborvertex_1)).abs() < COMP_CONST
                    && (first_y - m.vx_y(neighborvertex_1)).abs() < COMP_CONST
                {
                    firstVertexMatched = 11; // neighbor's 1st vertex is matched to first vertex
                } else if (first_x - m.vx_x(neighborvertex_2)).abs() < COMP_CONST
                    && (first_y - m.vx_y(neighborvertex_2)).abs() < COMP_CONST
                {
                    firstVertexMatched = 12; // neighbor's 2nd vertex is matched to first vertex
                } else if (first_x - m.vx_x(neighborvertex_3)).abs() < COMP_CONST
                    && (first_y - m.vx_y(neighborvertex_3)).abs() < COMP_CONST
                {
                    firstVertexMatched = 13; // neighbor's 3rd vertex is matched to first vertex
                }

                secondVertexMatched = 0;
                if (second_x - m.vx_x(neighborvertex_1)).abs() < COMP_CONST
                    && (second_y - m.vx_y(neighborvertex_1)).abs() < COMP_CONST
                {
                    secondVertexMatched = 21; // neighbor's 1st vertex is matched to second vertex
                } else if (second_x - m.vx_x(neighborvertex_2)).abs() < COMP_CONST
                    && (second_y - m.vx_y(neighborvertex_2)).abs() < COMP_CONST
                {
                    secondVertexMatched = 22; // neighbor's 2nd vertex is matched to second vertex
                } else if (second_x - m.vx_x(neighborvertex_3)).abs() < COMP_CONST
                    && (second_y - m.vx_y(neighborvertex_3)).abs() < COMP_CONST
                {
                    secondVertexMatched = 23; // neighbor's 3rd vertex is matched to second vertex
                }
            }
        } // if neighbor exists or not

        // C: the break test at the end of the loop body (acute.c:2193-2196)
        if (firstVertexMatched == 11 && (secondVertexMatched == 22 || secondVertexMatched == 23))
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
                thirdpoint[0] = m.vx_x(neighborvertex_3);
                thirdpoint[1] = m.vx_y(neighborvertex_3);
            } else if secondVertexMatched == 23 {
                thirdpoint[0] = m.vx_x(neighborvertex_2);
                thirdpoint[1] = m.vx_y(neighborvertex_2);
            } else {
                notFound = 1;
            }
        }
        12 => {
            if secondVertexMatched == 21 {
                thirdpoint[0] = m.vx_x(neighborvertex_3);
                thirdpoint[1] = m.vx_y(neighborvertex_3);
            } else if secondVertexMatched == 23 {
                thirdpoint[0] = m.vx_x(neighborvertex_1);
                thirdpoint[1] = m.vx_y(neighborvertex_1);
            } else {
                notFound = 1;
            }
        }
        13 => {
            if secondVertexMatched == 21 {
                thirdpoint[0] = m.vx_x(neighborvertex_2);
                thirdpoint[1] = m.vx_y(neighborvertex_2);
            } else if secondVertexMatched == 22 {
                thirdpoint[0] = m.vx_x(neighborvertex_1);
                thirdpoint[1] = m.vx_y(neighborvertex_1);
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

    /// A CCW fan of triangles around a center vertex with the given
    /// ring, triangle i = (center, ring[i], ring[i+1 mod k]), bonded
    /// around the center with the algorithm/algorithm/refine.rs fixture's opposite-
    /// direction convention: bond(T_i @orient 2, T_{i+1} @orient 0).
    /// The ring edges stay unbonded (hull), exactly like C's border.
    fn star_fan(
        m: &mut Mesh,
        center: (f64, f64),
        ring: &[(f64, f64)],
    ) -> (u32, Vec<u32>, Vec<Otri>) {
        let c = vxy(m, center.0, center.1);
        let r: Vec<u32> = ring.iter().map(|(x, y)| vxy(m, *x, *y)).collect();
        let k = ring.len();
        let mut tris = Vec::new();
        for i in 0..k {
            let t = m
                .make_triangle(m.tri_shape.usesegments, false)
                .expect("tri alloc");
            m.set_org(t, c);
            m.set_dest(t, r[i]);
            m.set_apex(t, r[(i + 1) % k]);
            tris.push(t);
        }
        for i in 0..k {
            let j = (i + 1) % k;
            m.bond(
                Otri {
                    tri: tris[i].tri,
                    orient: 2,
                },
                Otri {
                    tri: tris[j].tri,
                    orient: 0,
                },
            );
        }
        (c, r, tris)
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
    fn get_star_points_walks_the_ring_ccw() {
        // A fan of 4 triangles around the origin with the unit-square
        // ring: the star of the center, walked from badotri = T0 =
        // (c, r0, r1) with whichPoint = 1 (center torg, second = tapex
        // r1, terminator = tdest r0), is the ring starting at r1 and
        // stepping CCW: r1, r2, r3, r0 (acute.c:2091-2110).
        let b = behavior_q(20.0);
        let mut m = mesh(&b);
        let (c, _r, tris) = star_fan(
            &mut m,
            (0.0, 0.0),
            &[(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)],
        );
        let mut points = [0.0f64; 500];
        let n = get_star_points(
            &m,
            tris[0],
            c,
            m.dest(tris[0]),
            m.apex(tris[0]),
            1,
            &mut points,
        );
        assert_eq!(n, 4);
        assert_eq!(points[..8], [0.0, 1.0, -1.0, 0.0, 0.0, -1.0, 1.0, 0.0]);
        // whichPoint = 2 walks the star of tdest (r0): a ring vertex on
        // the hull whose ring edge (r0, r1) is unbonded: the walk dies
        // at the second step and reports 0 (the border case).
        let n2 = get_star_points(
            &m,
            tris[0],
            c,
            m.dest(tris[0]),
            m.apex(tris[0]),
            2,
            &mut points,
        );
        assert_eq!(n2, 0);
        // whichPoint = 3 (tapex r1) dies immediately: the pair
        // (r1, r0) spans the unbonded hull edge.
        let n3 = get_star_points(
            &m,
            tris[0],
            c,
            m.dest(tris[0]),
            m.apex(tris[0]),
            3,
            &mut points,
        );
        assert_eq!(n3, 0);
    }

    #[test]
    fn get_star_points_border_returns_zero() {
        // A lone unbonded triangle: every sym hits the dummy, the
        // walk's first getNeighborsVertex reports not-found and the
        // count collapses to 0 (acute.c:2104-2107).
        let b = Behavior::default_form();
        let mut m = mesh(&b);
        let (t, va, vb, vc) = lone_tri(&mut m, (0.0, 0.0), (2.0, 0.0), (1.0, 2.0));
        let mut points = [0.0f64; 500];
        assert_eq!(get_star_points(&m, t, va, vb, vc, 1, &mut points), 0);
    }

    #[test]
    fn get_neighbors_vertex_found_and_not_found() {
        let b = behavior_q(20.0);
        let mut m = mesh(&b);
        let (c, _r, tris) = star_fan(
            &mut m,
            (0.0, 0.0),
            &[(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)],
        );
        // The edge (c, r1) spans T0's orient-2 side and T1's orient-0
        // side: the neighbor's third vertex is r2 = (-1, 0), and the
        // returned handle is T1 at orient 0 (org c, dest r1).
        let mut third = [0.0f64; 2];
        let mut neigh = Otri {
            tri: DUMMY_TRI,
            orient: 0,
        };
        let cc = (m.vx_x(c), m.vx_y(c));
        let r1v = m.apex(tris[0]);
        let r1 = (m.vx_x(r1v), m.vx_y(r1v));
        assert_eq!(
            get_neighbors_vertex(&m, tris[0], cc.0, cc.1, r1.0, r1.1, &mut third, &mut neigh),
            0
        );
        assert_eq!(third, [-1.0, 0.0]);
        assert_eq!(m.org(neigh), c);
        assert_eq!(m.dest(neigh), r1v);
        // The hull edge (r0, r1): no neighbor contains both, so the
        // orientation loop runs to the end unmatched and notFound
        // returns 1; C's *neighotri = neighbor (acute.c:2238) then
        // writes the last sym'd neighbor, the orient-2 side (r1, c),
        // whose sym is the real T1 (not the dummy of the orient-1
        // hull side, which the loop has already moved past).
        let r0v = m.dest(tris[0]);
        let r0 = (m.vx_x(r0v), m.vx_y(r0v));
        assert_eq!(
            get_neighbors_vertex(&m, tris[0], r0.0, r0.1, r1.0, r1.1, &mut third, &mut neigh),
            1
        );
        assert_eq!(neigh.tri, tris[1].tri);
    }

    #[test]
    fn do_smoothing_relocates_the_free_center_vertex() {
        // End-to-end on the square fan: the center vertex c is free
        // (FREEVERTEX, the vertextype == 2 gate of acute.c:1916), its
        // star is the unit-square ring (all corners 90 degrees, so
        // polygonAngles passes at -q20), and the ring vertices sit on
        // the hull (their star walks die immediately, so only the p
        // try can produce a possibility). doSmoothing returns flag1
        // and writes the feasible-region centroid into newloc; the
        // scoped pool move (D23) restores the mesh-owned pool.
        let b = behavior_q(20.0);
        let mut m = mesh(&b);
        let (c, _r, tris) = star_fan(
            &mut m,
            (0.0, 0.0),
            &[(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)],
        );
        m.vx_set_type(c, crate::mesh::slots::FREE_VERTEX);
        assert_eq!(m.vx_type(c), crate::mesh::slots::FREE_VERTEX);
        let torg = c;
        let tdest = m.dest(tris[0]);
        let tapex = m.apex(tris[0]);
        let mut newloc = [0.0f64; 2];
        assert_eq!(
            do_smoothing(&mut m, &b, tris[0], torg, tdest, tapex, &mut newloc),
            1
        );
        // The suggested relocation is the feasible-region centroid:
        // inside the ring.
        assert!(newloc[0].abs() < 1.0 && newloc[1].abs() < 1.0);
        // The scoped pool move restored the pool: capacity and size
        // intact, the points buffers back in place.
        assert_eq!(m.acute_mem.size, 20);
        assert_eq!(m.acute_mem.points_p.len(), 500);
        assert_eq!(m.acute_mem.points_q.len(), 500);
        assert_eq!(m.acute_mem.points_r.len(), 500);
        // A non-free center cannot be relocated: the flag never sets
        // and doSmoothing reports 0 (the FREEVERTEX gate).
        m.vx_set_type(c, crate::mesh::slots::SEGMENT_VERTEX);
        let mut newloc2 = [0.0f64; 2];
        assert_eq!(
            do_smoothing(&mut m, &b, tris[0], torg, tdest, tapex, &mut newloc2),
            0
        );
    }
}
