//! The mirrors of the serial transformation bodies on the parallel
//! path (issue #90 tickets (c), (d)): the mechanical transform of the
//! `&mut Mesh` transliterations into `ParCtx` methods - the same C
//! bodies, the same call shapes, routed through the D35 store
//! wrapper's claim discipline instead of the serial `&mut` rule.
//! The serial zone keeps its untouched transliterations; every
//! difference between a mirror and its serial source is a transform
//! rule of this rung (the method receiver, the PhaseBehavior lend,
//! the per-worker scratch, the derived RNG stream of D37, the
//! steinerleft/hull atomics, the conflict checks at the loop heads).
//!
//! The attribute and doc blocks are carried from the serial sources
//! verbatim (they pin the C anchors and the clippy allowances the
//! C-parity bodies need).

use crate::algorithm::locate::LocateResult;
use crate::algorithm::transform::{InsertVertexResult, INSERTVERTEX_MARKER};
use crate::error::{Error, SegmentRecoveryKind};
use crate::mesh::handles::{
    decode, decode_subseg, encode, encode_subseg, Osub, Otri, DUMMY_SUB, DUMMY_TRI, NULL_ROW,
};
use crate::mesh::slots::{FREE_VERTEX, SEGMENT_VERTEX};
use crate::options::VertexSample;

use super::engine::{MirFail, ParCtx, PhaseBehavior, POOL_TRI, POOL_VX};

/// C: TRIPERBLOCK (triangle_config.h:120), the locate sampling
/// schedule's block size (the serial locate.rs twin).
const TRI_PER_BLOCK: i64 = 4092;
/// C: SAMPLEFACTOR (triangle_config.h:149), the serial locate.rs twin.
const SAMPLE_FACTOR: i64 = 11;

impl<'w, 'a> ParCtx<'w, 'a> {
    // ---------------------------------------------------------------------

    /// C: flip (triangle.c:2664-2746). Transform two triangles to two different
    /// triangles by flipping an edge counterclockwise within a quadrilateral.
    /// The triangles abc and bad are deleted and replaced by the triangles cdb
    /// and dca. The triangles that represent abc and bad are NOT deallocated;
    /// they are reused for dca and cdb, respectively. Hence, any handles that
    /// may have held the original triangles are still valid, although not
    /// directed as they were before. WARNING (C comment): this transformation
    /// is geometrically valid only if the quadrilateral adbc is convex, and
    /// only if there is no subsegment between the triangles abc and bad; the
    /// routine does not check either precondition. (C passes behavior* b; the
    /// body reads mesh storage only.)
    pub(crate) fn flip(&mut self, _b: &PhaseBehavior, flipedge: Otri) {
        // Identify the vertices of the quadrilateral.
        let rightvertex = self.org(flipedge);
        let leftvertex = self.dest(flipedge);
        let botvertex = self.apex(flipedge);
        let top = self.sym(flipedge);
        let farvertex = self.apex(top);

        // Identify the casing of the quadrilateral.
        let topleft = top.lprev();
        let toplcasing = self.sym(topleft);
        let topright = top.lnext();
        let toprcasing = self.sym(topright);
        let botleft = flipedge.lnext();
        let botlcasing = self.sym(botleft);
        let botright = flipedge.lprev();
        let botrcasing = self.sym(botright);
        // Rotate the quadrilateral one-quarter turn counterclockwise.
        self.bond(topleft, botlcasing);
        self.bond(botleft, botrcasing);
        self.bond(botright, toprcasing);
        self.bond(topright, toplcasing);

        if self.shared.mesh.phase.checksegments {
            // Check for subsegments and rebond them to the quadrilateral.
            let toplsubseg = self.tri_subseg(topleft);
            let botlsubseg = self.tri_subseg(botleft);
            let botrsubseg = self.tri_subseg(botright);
            let toprsubseg = self.tri_subseg(topright);
            if toplsubseg.ss == DUMMY_SUB {
                self.dissolve_tri_subseg(topright);
            } else {
                self.bond_tri_subseg(topright, toplsubseg);
            }
            if botlsubseg.ss == DUMMY_SUB {
                self.dissolve_tri_subseg(topleft);
            } else {
                self.bond_tri_subseg(topleft, botlsubseg);
            }
            if botrsubseg.ss == DUMMY_SUB {
                self.dissolve_tri_subseg(botleft);
            } else {
                self.bond_tri_subseg(botleft, botrsubseg);
            }
            if toprsubseg.ss == DUMMY_SUB {
                self.dissolve_tri_subseg(botright);
            } else {
                self.bond_tri_subseg(botright, toprsubseg);
            }
        }

        // New vertex assignments for the rotated quadrilateral.
        self.set_org(flipedge, farvertex);
        self.set_dest(flipedge, botvertex);
        self.set_apex(flipedge, rightvertex);
        self.set_org(top, botvertex);
        self.set_dest(top, farvertex);
        self.set_apex(top, leftvertex);
    }

    // ---------------------------------------------------------------------

    /// C: unflip (triangle.c:2785-2862). Transform two triangles to two
    /// different triangles by flipping an edge clockwise within a quadrilateral.
    /// Reverses the flip() operation so that the data structures representing
    /// the triangles are back where they were before the flip(). WARNING (C
    /// comment): valid only for a convex quadrilateral with no subsegment on
    /// the shared edge; the routine does not check. (C passes behavior* b; the
    /// body reads mesh storage only.)
    pub(crate) fn unflip(&mut self, _b: &PhaseBehavior, flipedge: Otri) {
        // Identify the vertices of the quadrilateral.
        let rightvertex = self.org(flipedge);
        let leftvertex = self.dest(flipedge);
        let botvertex = self.apex(flipedge);
        let top = self.sym(flipedge);
        let farvertex = self.apex(top);

        // Identify the casing of the quadrilateral.
        let topleft = top.lprev();
        let toplcasing = self.sym(topleft);
        let topright = top.lnext();
        let toprcasing = self.sym(topright);
        let botleft = flipedge.lnext();
        let botlcasing = self.sym(botleft);
        let botright = flipedge.lprev();
        let botrcasing = self.sym(botright);
        // Rotate the quadrilateral one-quarter turn clockwise.
        self.bond(topleft, toprcasing);
        self.bond(botleft, toplcasing);
        self.bond(botright, botlcasing);
        self.bond(topright, botrcasing);

        if self.shared.mesh.phase.checksegments {
            // Check for subsegments and rebond them to the quadrilateral.
            let toplsubseg = self.tri_subseg(topleft);
            let botlsubseg = self.tri_subseg(botleft);
            let botrsubseg = self.tri_subseg(botright);
            let toprsubseg = self.tri_subseg(topright);
            if toplsubseg.ss == DUMMY_SUB {
                self.dissolve_tri_subseg(botleft);
            } else {
                self.bond_tri_subseg(botleft, toplsubseg);
            }
            if botlsubseg.ss == DUMMY_SUB {
                self.dissolve_tri_subseg(botright);
            } else {
                self.bond_tri_subseg(botright, botlsubseg);
            }
            if botrsubseg.ss == DUMMY_SUB {
                self.dissolve_tri_subseg(topright);
            } else {
                self.bond_tri_subseg(topright, botrsubseg);
            }
            if toprsubseg.ss == DUMMY_SUB {
                self.dissolve_tri_subseg(topleft);
            } else {
                self.bond_tri_subseg(topleft, toprsubseg);
            }
        }

        // New vertex assignments for the rotated quadrilateral.
        self.set_org(flipedge, botvertex);
        self.set_dest(flipedge, farvertex);
        self.set_apex(flipedge, leftvertex);
        self.set_org(top, farvertex);
        self.set_dest(top, botvertex);
        self.set_apex(top, rightvertex);
    }

    // ---------------------------------------------------------------------

    /// C: insertvertex (triangle.c:2920-3465). Insert a vertex into a Delaunay
    /// triangulation, performing flips as necessary to maintain the Delaunay
    /// property. The point 'newvertex' is located (through 'searchtri' when the
    /// caller provides a live starting handle, through locate() otherwise; a
    /// 'searchtri' on the sentinel row is the C searchtri.tri == dummytri, "no
    /// starting triangle"). The vertex is found on an existing vertex
    /// (DUPLICATEVERTEX, 'searchtri' then has it as origin), on a subsegment
    /// (VIOLATINGVERTEX, 'searchtri' then has it as primary edge; possibly
    /// enqueued for encroachment when 'segmentflaws' is set), or inserted:
    /// inside a triangle (split into three) or on an edge (the two adjacent
    /// triangles split into four, the boundary case splits one into two and
    /// grows the hull), then edge flips restore the Delaunay property.
    /// 'splitseg' (Some) is the subsegment the caller wants split; C requires
    /// 'searchtri' to be the triangle reached by pivoting from it, and no point
    /// location is done. The return value is SUCCESSFULVERTEX, or
    /// ENCROACHINGVERTEX when a checked subsegment is encroached (unreachable
    /// until algorithm/algorithm/quality.rs lands; see the module doc). On return 'searchtri' has
    /// the new (or existing) vertex as origin. insertvertex() does not use
    /// flip() for reasons of speed; some information can be reused from edge
    /// flip to edge flip (C comments preserved in the body). The C five-value
    /// 'attribs > 0' collapses to the bool 'attribs' for the nonzero value the
    /// callers pass today.
    #[allow(clippy::too_many_arguments)] // the C signature carries eight parameters
    pub(crate) fn insert_vertex(
        &mut self,
        b: &PhaseBehavior,
        newvertex: u32,
        searchtri: &mut Otri,
        splitseg: Option<&mut Osub>,
        segmentflaws: bool,
        triflaws: bool,
        attribs: bool,
    ) -> Result<InsertVertexResult, MirFail> {
        // The search point as locate and the predicates see it (C: the REAL*
        // newvertex pointer; D1 copies the coordinates through the chokepoint).
        let newvertex_pt = (self.vx_x(newvertex), self.vx_y(newvertex));
        let newvertex_v = [newvertex_pt.0, newvertex_pt.1, 0.0];

        let mut horiz: Otri;
        let intersect: LocateResult;
        if splitseg.is_none() {
            // Find the location of the vertex to be inserted.  Check if a good
            //   starting triangle has already been provided by the caller.
            if searchtri.tri == DUMMY_TRI {
                // Find a boundary triangle.
                let mut boundary = Otri {
                    tri: DUMMY_TRI,
                    orient: 0,
                };
                self.sym_self(&mut boundary);
                // Search for a triangle containing 'newvertex'.
                horiz = boundary;
                intersect = self.locate(b, newvertex_pt, &mut horiz);
            } else {
                // Start searching from the triangle provided by the caller.
                horiz = *searchtri;
                intersect = self.precise_locate(b, newvertex_pt, &mut horiz, true);
            }
        } else {
            // The calling routine provides the subsegment in which
            //   the vertex is inserted.
            horiz = *searchtri;
            intersect = LocateResult::OnEdge;
        }

        // The locate guard: a conflict raised inside the walk means
        // the located state is null-word garbage; no decision after
        // it may run (not even the on-edge/segment arms).
        if self.conflict.get() {
            return Err(MirFail::Conflict);
        }

        if intersect == LocateResult::OnVertex {
            // There's already a vertex there.  Return in 'searchtri' a triangle
            //   whose origin is the existing vertex.
            *searchtri = horiz;
            self.search.recenttri = Some(horiz);
            return Ok(InsertVertexResult::DuplicateVertex);
        }
        if intersect == LocateResult::OnEdge || intersect == LocateResult::Outside {
            // The vertex falls on an edge or boundary.
            if self.shared.mesh.phase.checksegments && splitseg.is_none() {
                // Check whether the vertex falls on a subsegment.
                let brokensubseg = self.tri_subseg(horiz);
                if brokensubseg.ss != DUMMY_SUB {
                    // The vertex falls on a subsegment, and hence will not be inserted.
                    if segmentflaws {
                        let mut enq = b.nobisect != 2;
                        if enq && b.nobisect == 1 {
                            // This subsegment may be split only if it is an
                            //   internal boundary.
                            let testtri = self.sym(horiz);
                            enq = testtri.tri != DUMMY_TRI;
                        }
                        if enq {
                            // Add the subsegment to the list of encroached subsegments.
                            let encroached = self.bad_subseg_alloc()?;
                            self.set_bad_sub_seg_enc(encroached, encode_subseg(brokensubseg));
                            self.set_bad_sub_seg_org(encroached, self.subseg_org(brokensubseg));
                            self.set_bad_sub_seg_dest(encroached, self.subseg_dest(brokensubseg));
                            self.push_bad_subseg(encroached)?;
                        }
                    }
                    // Return a handle whose primary edge contains the vertex,
                    //   which has not been inserted.
                    *searchtri = horiz;
                    self.search.recenttri = Some(horiz);
                    return Ok(InsertVertexResult::ViolatingVertex);
                }
            }

            // Insert the vertex on an edge, dividing one triangle into two (if
            //   the edge lies on a boundary) or two triangles into four.
            let botright = horiz.lprev();
            let botrcasing = self.sym(botright);
            let mut topright = self.sym(horiz);
            // Is there a second triangle?  (Or does this edge lie on a boundary?)
            let mirrorflag = topright.tri != DUMMY_TRI;
            let mut newtopright: Option<Otri> = None;
            let toprcasing;
            if mirrorflag {
                topright.lnext_self();
                toprcasing = self.sym(topright);
                newtopright = Some(self.make_triangle(b.usesegments, b.vararea)?);
            } else {
                // Splitting a boundary edge increases the number of boundary edges.
                self.hull_grow();
                // (C leaves toprcasing uninitialized here; the value is never read
                //   on the boundary path. The sentinel row is the deterministic
                //   placeholder.)
                toprcasing = Otri {
                    tri: DUMMY_TRI,
                    orient: 0,
                };
            }
            let mut newbotright = self.make_triangle(b.usesegments, b.vararea)?;

            // Set the vertices of changed and new triangles.
            let rightvertex = self.org(horiz);
            let leftvertex = self.dest(horiz);
            let botvertex = self.apex(horiz);
            self.set_org(newbotright, botvertex);
            self.set_dest(newbotright, rightvertex);
            self.set_apex(newbotright, newvertex);
            self.set_org(horiz, newvertex);

            // Interpolate attributes of new vertex.
            if attribs && self.shared.mesh.input.nextras > 0 {
                // TODO: vertex attribute interpolation
                //   The new vertex lies on the segment (rightvertex, leftvertex),
                //   so we could use line interpolation.
                self.interpolate(
                    newvertex,
                    rightvertex,
                    leftvertex,
                    botvertex,
                    self.shared.mesh.input.nextras,
                );
            }

            for i in 0..self.shared.mesh.input.eextras {
                if self.conflict.get() {
                    return Err(MirFail::Conflict);
                }
                // Set the element attributes of a new triangle.
                self.set_tri_attribute(
                    newbotright.tri,
                    i as usize,
                    self.tri_attribute(botright.tri, i as usize),
                );
            }
            if b.vararea {
                // Set the area constraint of a new triangle.
                self.set_tri_area_bound(newbotright.tri, self.tri_area_bound(botright.tri));
            }
            if mirrorflag {
                let newtopright = newtopright.expect("mirror set newtopright");
                let topvertex = self.dest(topright);
                self.set_org(newtopright, rightvertex);
                self.set_dest(newtopright, topvertex);
                self.set_apex(newtopright, newvertex);
                self.set_org(topright, newvertex);
                for i in 0..self.shared.mesh.input.eextras {
                    if self.conflict.get() {
                        return Err(MirFail::Conflict);
                    }
                    // Set the element attributes of another new triangle.
                    self.set_tri_attribute(
                        newtopright.tri,
                        i as usize,
                        self.tri_attribute(topright.tri, i as usize),
                    );
                }
                if b.vararea {
                    // Set the area constraint of another new triangle.
                    self.set_tri_area_bound(newtopright.tri, self.tri_area_bound(topright.tri));
                }
            }

            // There may be subsegments that need to be bonded
            //   to the new triangle(s).
            if self.shared.mesh.phase.checksegments {
                let botrsubseg = self.tri_subseg(botright);
                if botrsubseg.ss != DUMMY_SUB {
                    self.dissolve_tri_subseg(botright);
                    self.bond_tri_subseg(newbotright, botrsubseg);
                }
                if mirrorflag {
                    let toprsubseg = self.tri_subseg(topright);
                    if toprsubseg.ss != DUMMY_SUB {
                        self.dissolve_tri_subseg(topright);
                        self.bond_tri_subseg(
                            newtopright.expect("mirror set newtopright"),
                            toprsubseg,
                        );
                    }
                }
            }

            // Bond the new triangle(s) to the surrounding triangles.
            self.bond(newbotright, botrcasing);
            newbotright.lprev_self();
            self.bond(newbotright, botright);
            newbotright.lprev_self();
            if mirrorflag {
                let mut newtopright = newtopright.expect("mirror set newtopright");
                self.bond(newtopright, toprcasing);
                newtopright.lnext_self();
                self.bond(newtopright, topright);
                newtopright.lnext_self();
                self.bond(newtopright, newbotright);
            }

            if let Some(splitseg) = splitseg {
                // Split the subsegment into two.
                self.set_subseg_dest(*splitseg, newvertex);
                let segmentorg = self.segment_org(*splitseg);
                let segmentdest = self.segment_dest(*splitseg);
                splitseg.sym_self();
                let rightsubseg = self.pivot_subseg(*splitseg);
                let bndmark = self.sub_mark(splitseg.ss);
                self.insert_subseg(b, newbotright, bndmark)?;
                let mut newsubseg = self.tri_subseg(newbotright);
                self.set_segment_org(newsubseg, segmentorg);
                self.set_segment_dest(newsubseg, segmentdest);
                self.bond_subsegs(*splitseg, newsubseg);
                newsubseg.sym_self();
                self.bond_subsegs(newsubseg, rightsubseg);
                splitseg.sym_self();
                // Transfer the subsegment's boundary marker to the vertex
                //   if required.
                if self.vx_mark(newvertex) == 0 {
                    self.vx_set_mark(newvertex, self.sub_mark(splitseg.ss));
                }
            }

            if self.shared.mesh.phase.checkquality {
                self.flip_restart();
                let row = self.flip_alloc()?;
                self.set_flip_flipped_tri(row, encode(horiz));
                self.set_flip_prev_flip(row, INSERTVERTEX_MARKER);
                self.lastflip = row;
            }

            // Position 'horiz' on the first edge to check for
            //   the Delaunay property.
            horiz.lnext_self();
        } else {
            // Insert the vertex in a triangle, splitting it into three.
            let botleft = horiz.lnext();
            let botright = horiz.lprev();
            let botlcasing = self.sym(botleft);
            let botrcasing = self.sym(botright);
            let mut newbotleft = self.make_triangle(b.usesegments, b.vararea)?;
            let mut newbotright = self.make_triangle(b.usesegments, b.vararea)?;

            // Set the vertices of changed and new triangles.
            let rightvertex = self.org(horiz);
            let leftvertex = self.dest(horiz);
            let botvertex = self.apex(horiz);

            // Interpolate attributes of new vertex.
            if attribs && self.shared.mesh.input.nextras > 0 {
                self.interpolate(
                    newvertex,
                    rightvertex,
                    leftvertex,
                    botvertex,
                    self.shared.mesh.input.nextras,
                );
            }

            self.set_org(newbotleft, leftvertex);
            self.set_dest(newbotleft, botvertex);
            self.set_apex(newbotleft, newvertex);
            self.set_org(newbotright, botvertex);
            self.set_dest(newbotright, rightvertex);
            self.set_apex(newbotright, newvertex);
            self.set_apex(horiz, newvertex);
            for i in 0..self.shared.mesh.input.eextras {
                if self.conflict.get() {
                    return Err(MirFail::Conflict);
                }
                // Set the element attributes of the new triangles.
                let attrib = self.tri_attribute(horiz.tri, i as usize);
                self.set_tri_attribute(newbotleft.tri, i as usize, attrib);
                self.set_tri_attribute(newbotright.tri, i as usize, attrib);
            }
            if b.vararea {
                // Set the area constraint of the new triangles.
                let area = self.tri_area_bound(horiz.tri);
                self.set_tri_area_bound(newbotleft.tri, area);
                self.set_tri_area_bound(newbotright.tri, area);
            }

            // There may be subsegments that need to be bonded
            //   to the new triangles.
            if self.shared.mesh.phase.checksegments {
                let botlsubseg = self.tri_subseg(botleft);
                if botlsubseg.ss != DUMMY_SUB {
                    self.dissolve_tri_subseg(botleft);
                    self.bond_tri_subseg(newbotleft, botlsubseg);
                }
                let botrsubseg = self.tri_subseg(botright);
                if botrsubseg.ss != DUMMY_SUB {
                    self.dissolve_tri_subseg(botright);
                    self.bond_tri_subseg(newbotright, botrsubseg);
                }
            }

            // Bond the new triangles to the surrounding triangles.
            self.bond(newbotleft, botlcasing);
            self.bond(newbotright, botrcasing);
            newbotleft.lnext_self();
            newbotright.lprev_self();
            self.bond(newbotleft, newbotright);
            newbotleft.lnext_self();
            self.bond(botleft, newbotleft);
            newbotright.lprev_self();
            self.bond(botright, newbotright);

            if self.shared.mesh.phase.checkquality {
                self.flip_restart();
                let row = self.flip_alloc()?;
                self.set_flip_flipped_tri(row, encode(horiz));
                self.set_flip_prev_flip(row, NULL_ROW);
                self.lastflip = row;
            }
        }

        // The insertion is successful by default, unless an encroached
        //   subsegment is found (C's 'success' can only become
        //   ENCROACHINGVERTEX at the subsegment check of the flip loop).
        let mut success = InsertVertexResult::SuccessfulVertex;
        // Circle around the newly inserted vertex, checking each edge opposite
        //   it for the Delaunay property.  Non-Delaunay edges are flipped.
        //   'horiz' is always the edge being checked.  'first' marks where to
        //   stop circling.
        let first = self.org(horiz);
        let mut rightvertex = first;
        let mut leftvertex = self.dest(horiz);
        // Circle until finished.  Each pass flips an edge, which adds a triangle
        //   around the new vertex, or moves on to the next edge, so more passes
        //   than twice the triangles in the mesh means the flips are going in
        //   circles.  Input whose segments cross can leave the mesh that way.
        //   The vertex is in the mesh either way; the caller is told to stop.
        let mut circles: i64 = 0;
        loop {
            if self.conflict.get() {
                return Err(MirFail::Conflict);
            }
            circles += 1;
            if circles > 2 * self.live_tri_count() {
                self.set_cyclefail();
                return Ok(InsertVertexResult::SuccessfulVertex);
            }
            // By default, the edge will be flipped.
            let mut doflip = true;

            if self.shared.mesh.phase.checksegments {
                // Check for a subsegment, which cannot be flipped.
                let checksubseg = self.tri_subseg(horiz);
                if checksubseg.ss != DUMMY_SUB {
                    // The edge is a subsegment and cannot be flipped.
                    doflip = false;
                    if segmentflaws {
                        // Does the new vertex encroach upon this subsegment?
                        //   A vertex on the far side may encroach upon it
                        //   too; that one was there before, and is left for
                        //   the subsegment queue.
                        let subsegorg = self.subseg_org(checksubseg);
                        let subsegdest = self.subseg_dest(checksubseg);
                        if self.check_seg_for_encroachment(b, checksubseg)? != 0
                            && self.in_lens_par(
                                b,
                                self.vertex_coords(subsegorg),
                                self.vertex_coords(subsegdest),
                                newvertex_v,
                            )
                        {
                            success = InsertVertexResult::EncroachingVertex;
                        }
                    }
                }
            }

            if doflip {
                // Check if the edge is a boundary edge.
                let top = self.sym(horiz);
                if top.tri == DUMMY_TRI {
                    // The edge is a boundary edge and cannot be flipped.
                    doflip = false;
                } else {
                    // Find the vertex on the other side of the edge.
                    let farvertex = self.apex(top);
                    // In the incremental Delaunay triangulation algorithm, any of
                    //   'leftvertex', 'rightvertex', and 'farvertex' could be vertices
                    //   of the triangular bounding box.  These vertices must be
                    //   treated as if they are infinitely distant, even though their
                    //   "coordinates" are not.
                    if leftvertex == self.shared.mesh.infinite.infvertex1
                        || leftvertex == self.shared.mesh.infinite.infvertex2
                        || leftvertex == self.shared.mesh.infinite.infvertex3
                    {
                        // 'leftvertex' is infinitely distant.  Check the convexity of
                        //   the boundary of the triangulation.  'farvertex' might be
                        //   infinite as well, but trust me, this same condition should
                        //   be applied.
                        doflip = self.counterclockwise(
                            b,
                            newvertex_v,
                            self.vertex_coords(rightvertex),
                            self.vertex_coords(farvertex),
                        ) > 0.0;
                    } else if rightvertex == self.shared.mesh.infinite.infvertex1
                        || rightvertex == self.shared.mesh.infinite.infvertex2
                        || rightvertex == self.shared.mesh.infinite.infvertex3
                    {
                        // 'rightvertex' is infinitely distant.  Check the convexity of
                        //   the boundary of the triangulation.  'farvertex' might be
                        //   infinite as well, but trust me, this same condition should
                        //   be applied.
                        doflip = self.counterclockwise(
                            b,
                            self.vertex_coords(farvertex),
                            self.vertex_coords(leftvertex),
                            newvertex_v,
                        ) > 0.0;
                    } else if farvertex == self.shared.mesh.infinite.infvertex1
                        || farvertex == self.shared.mesh.infinite.infvertex2
                        || farvertex == self.shared.mesh.infinite.infvertex3
                    {
                        // 'farvertex' is infinitely distant and cannot be inside
                        //   the circumcircle of the triangle 'horiz'.
                        doflip = false;
                    } else {
                        // Test whether the edge is locally Delaunay.
                        doflip = self.incircle(
                            b,
                            self.vertex_coords(leftvertex),
                            newvertex_v,
                            self.vertex_coords(rightvertex),
                            self.vertex_coords(farvertex),
                        ) > 0.0;
                    }
                    if doflip {
                        // We made it!  Flip the edge 'horiz' by rotating its containing
                        //   quadrilateral (the two triangles adjacent to 'horiz').
                        // Identify the casing of the quadrilateral.
                        let topleft = top.lprev();
                        let toplcasing = self.sym(topleft);
                        let topright = top.lnext();
                        let toprcasing = self.sym(topright);
                        let botleft = horiz.lnext();
                        let botlcasing = self.sym(botleft);
                        let botright = horiz.lprev();
                        let botrcasing = self.sym(botright);
                        // Rotate the quadrilateral one-quarter turn counterclockwise.
                        self.bond(topleft, botlcasing);
                        self.bond(botleft, botrcasing);
                        self.bond(botright, toprcasing);
                        self.bond(topright, toplcasing);
                        if self.shared.mesh.phase.checksegments {
                            // Check for subsegments and rebond them to the quadrilateral.
                            let toplsubseg = self.tri_subseg(topleft);
                            let botlsubseg = self.tri_subseg(botleft);
                            let botrsubseg = self.tri_subseg(botright);
                            let toprsubseg = self.tri_subseg(topright);
                            if toplsubseg.ss == DUMMY_SUB {
                                self.dissolve_tri_subseg(topright);
                            } else {
                                self.bond_tri_subseg(topright, toplsubseg);
                            }
                            if botlsubseg.ss == DUMMY_SUB {
                                self.dissolve_tri_subseg(topleft);
                            } else {
                                self.bond_tri_subseg(topleft, botlsubseg);
                            }
                            if botrsubseg.ss == DUMMY_SUB {
                                self.dissolve_tri_subseg(botleft);
                            } else {
                                self.bond_tri_subseg(botleft, botrsubseg);
                            }
                            if toprsubseg.ss == DUMMY_SUB {
                                self.dissolve_tri_subseg(botright);
                            } else {
                                self.bond_tri_subseg(botright, toprsubseg);
                            }
                        }
                        // New vertex assignments for the rotated quadrilateral.
                        self.set_org(horiz, farvertex);
                        self.set_dest(horiz, newvertex);
                        self.set_apex(horiz, rightvertex);
                        self.set_org(top, newvertex);
                        self.set_dest(top, farvertex);
                        self.set_apex(top, leftvertex);
                        for i in 0..self.shared.mesh.input.eextras {
                            if self.conflict.get() {
                                return Err(MirFail::Conflict);
                            }
                            // Take the average of the two triangles' attributes.
                            let attrib = 0.5
                                * (self.tri_attribute(top.tri, i as usize)
                                    + self.tri_attribute(horiz.tri, i as usize));
                            self.set_tri_attribute(top.tri, i as usize, attrib);
                            self.set_tri_attribute(horiz.tri, i as usize, attrib);
                        }
                        if b.vararea {
                            // Take the average of the two triangles' area constraints.
                            //   This prevents small area constraints from migrating a
                            //   long, long way from their original location due to flips.
                            let area = if self.tri_area_bound(top.tri) <= 0.0
                                || self.tri_area_bound(horiz.tri) <= 0.0
                            {
                                -1.0
                            } else {
                                0.5 * (self.tri_area_bound(top.tri)
                                    + self.tri_area_bound(horiz.tri))
                            };
                            self.set_tri_area_bound(top.tri, area);
                            self.set_tri_area_bound(horiz.tri, area);
                        }

                        if self.shared.mesh.phase.checkquality {
                            let newflip = self.flip_alloc()?;
                            self.set_flip_flipped_tri(newflip, encode(horiz));
                            self.set_flip_prev_flip(newflip, self.lastflip);
                            self.lastflip = newflip;
                        }

                        // On the next iterations, consider the two edges that were
                        //   exposed (this is, are now visible to the newly inserted
                        //   vertex) by the edge flip.
                        horiz.lprev_self();
                        leftvertex = farvertex;
                    }
                }
            }
            if !doflip {
                // The handle 'horiz' is accepted as locally Delaunay.
                if triflaws {
                    // Check the triangle 'horiz' for quality.
                    self.test_triangle(b, horiz)?;
                }
                // Look for the next edge around the newly inserted vertex.
                horiz.lnext_self();
                let testtri = self.sym(horiz);
                // Check for finishing a complete revolution about the new vertex, or
                //   falling outside  of the triangulation.  The latter will happen
                //   when a vertex is inserted at a boundary.
                if leftvertex == first || testtri.tri == DUMMY_TRI {
                    // We're done.  Return a triangle whose origin is the new vertex.
                    let l = horiz.lnext();
                    *searchtri = l;
                    self.search.recenttri = Some(l);
                    return Ok(success);
                }
                // Finish finding the next edge around the newly inserted vertex.
                horiz = testtri.lnext();
                rightvertex = leftvertex;
                leftvertex = self.dest(horiz);
            }
        }
    }

    // ---------------------------------------------------------------------

    /// C: triangulatepolygon (triangle.c:3559-3612). Find the Delaunay
    /// triangulation of a polygon that has a certain "nice" shape. This
    /// includes the polygons that result from deletion of a vertex or insertion
    /// of a segment. The 'edgecount' parameter is the number of sides of the
    /// polygon, including its base. 'doflip' is set if the final flip will be
    /// performed, resulting in a fan of one triangle; if not, the final flip is
    /// not performed, resulting in a fan of two triangles. 'triflaws' is a
    /// flag that determines whether the new triangles should be tested for
    /// quality. On completion 'lastedge' is the last remaining triangle, or
    /// the leftmost of the last two. (C comments preserved in the body.)
    ///
    /// Returns Oom exactly when a triflaws quality test reaches the
    /// bad-triangle pool bridge (C cannot fail there).
    pub(crate) fn triangulate_polygon(
        &mut self,
        b: &PhaseBehavior,
        firstedge: &Otri,
        lastedge: &mut Otri,
        edgecount: i32,
        doflip: bool,
        triflaws: bool,
    ) -> Result<(), MirFail> {
        // Identify the base vertices.
        let leftbasevertex = self.apex(*lastedge);
        let rightbasevertex = self.dest(*firstedge);

        // Find the best vertex to connect the base to.
        let mut besttri = self.onext(*firstedge);
        let mut bestvertex = self.dest(besttri);
        let mut testtri = besttri;
        let mut bestnumber: i32 = 1;
        for i in 2..=edgecount - 2 {
            if self.conflict.get() {
                return Err(MirFail::Conflict);
            }
            self.onext_self(&mut testtri);
            let testvertex = self.dest(testtri);
            // Is this a better vertex?
            if self.incircle(
                b,
                self.vertex_coords(leftbasevertex),
                self.vertex_coords(rightbasevertex),
                self.vertex_coords(bestvertex),
                self.vertex_coords(testvertex),
            ) > 0.0
            {
                besttri = testtri;
                bestvertex = testvertex;
                bestnumber = i;
            }
        }
        if bestnumber > 1 {
            // Recursively triangulate the smaller polygon on the right.
            let mut tempedge = self.oprev(besttri);
            self.triangulate_polygon(b, firstedge, &mut tempedge, bestnumber + 1, true, triflaws)?;
        }
        if bestnumber < edgecount - 2 {
            // Recursively triangulate the smaller polygon on the left.
            let tempedge = self.sym(besttri);
            self.triangulate_polygon(
                b,
                &besttri,
                lastedge,
                edgecount - bestnumber,
                true,
                triflaws,
            )?;
            // Find 'besttri' again; it may have been lost to edge flips.
            besttri = self.sym(tempedge);
        }
        if doflip {
            // Do one final edge flip.
            self.flip(b, besttri);
            if triflaws {
                // Check the quality of the newly committed triangle.
                let testtri = self.sym(besttri);
                self.test_triangle(b, testtri)?;
            }
        }
        // Return the base triangle.
        *lastedge = besttri;
        Ok(())
    }

    // ---------------------------------------------------------------------

    /// C: deletevertex (triangle.c:3638-3702). Delete a vertex from a Delaunay
    /// triangulation, ensuring that the triangulation remains Delaunay. The
    /// origin of 'deltri' is deleted. The union of the triangles adjacent to
    /// this vertex is a polygon, for which the Delaunay triangulation is found.
    /// Two triangles are removed from the mesh. Only interior vertices that do
    /// not lie on a subsegment are candidates for deletion.
    ///
    /// Returns Oom exactly when a quality test reaches the bad-triangle pool
    /// bridge (C cannot fail there).
    ///
    /// The quality flank (the triflaws triangulatepolygon argument, the
    /// post-relocation testtriangle) is the #28 restoration.
    pub(crate) fn delete_vertex(
        &mut self,
        b: &PhaseBehavior,
        deltri: &mut Otri,
    ) -> Result<(), MirFail> {
        let delvertex = self.org(*deltri);
        // C: vertexdealloc (triangle.c:1262-1271).
        self.vx_dealloc(delvertex);

        // Count the degree of the vertex being deleted.
        let mut countingtri = self.onext(*deltri);
        let mut edgecount: i32 = 1;
        while *deltri != countingtri {
            if self.conflict.get() {
                return Err(MirFail::Conflict);
            }
            // C SELF_CHECK (compiled out of the oracle): the boundary-walk
            //   guard mirrors internalerror()'s impossible state only.
            debug_assert!(
                countingtri.tri != DUMMY_TRI,
                "attempt to delete a boundary vertex"
            );
            edgecount += 1;
            self.onext_self(&mut countingtri);
        }
        // C SELF_CHECK (compiled out of the oracle): the degree guard mirrors
        //   internalerror()'s impossible state only.
        debug_assert!(edgecount >= 3, "vertex of degree < 3");

        if edgecount > 3 {
            // Triangulate the polygon defined by the union of all triangles
            //   adjacent to the vertex being deleted.  Check the quality of
            //   the resulting triangles.
            let firstedge = self.onext(*deltri);
            let mut lastedge = self.oprev(*deltri);
            self.triangulate_polygon(
                b,
                &firstedge,
                &mut lastedge,
                edgecount,
                false,
                b.nobisect == 0,
            )?;
        }
        // Splice out two triangles.
        let deltriright = (*deltri).lprev();
        let lefttri = self.dnext(*deltri);
        let leftcasing = self.sym(lefttri);
        let righttri = self.oprev(deltriright);
        let rightcasing = self.sym(righttri);
        self.bond(*deltri, leftcasing);
        self.bond(deltriright, rightcasing);
        let leftsubseg = self.tri_subseg(lefttri);
        if leftsubseg.ss != DUMMY_SUB {
            self.bond_tri_subseg(*deltri, leftsubseg);
        }
        let rightsubseg = self.tri_subseg(righttri);
        if rightsubseg.ss != DUMMY_SUB {
            self.bond_tri_subseg(deltriright, rightsubseg);
        }

        // Set the new origin of 'deltri' and check its quality.
        let neworg = self.org(lefttri);
        self.set_org(*deltri, neworg);
        if b.nobisect == 0 {
            self.test_triangle(b, *deltri)?;
        }

        // Delete the two spliced-out triangles.
        // C: triangledealloc (triangle.c:1196-1202).
        self.tri_dealloc(lefttri.tri);
        self.tri_dealloc(righttri.tri);
        Ok(())
    }

    // ---------------------------------------------------------------------

    /// C: undovertex (triangle.c:3730-3818). Undo the most recent vertex
    /// insertion. Walks through the list of transformations (flips and a
    /// vertex insertion) in the reverse of the order in which they were done,
    /// and undoes them. The inserted vertex is removed from the triangulation;
    /// two triangles (possibly just one) are also deallocated. (The inserted
    /// vertex's row itself stays allocated, exactly like the C body, which
    /// leaves the vertex dealloc to its callers; C comments preserved.)
    pub(crate) fn undo_vertex(&mut self, b: &PhaseBehavior) {
        // Walk through the list of transformations (flips and a vertex insertion)
        //   in the reverse of the order in which they were done, and undo them.
        while self.lastflip != NULL_ROW {
            // Find a triangle involved in the last unreversed transformation.
            let cur = self.lastflip;
            let mut fliptri = decode(self.flip_flipped_tri(cur));

            // We are reversing one of three transformations:  a trisection of one
            //   triangle into three (by inserting a vertex in the triangle), a
            //   bisection of two triangles into four (by inserting a vertex in an
            //   edge), or an edge flip.
            if self.flip_prev_flip(cur) == NULL_ROW {
                // Restore a triangle that was split into three triangles,
                //   so it is again one triangle.
                let mut botleft = self.dprev(fliptri);
                botleft.lnext_self();
                let mut botright = self.onext(fliptri);
                botright.lprev_self();
                let botlcasing = self.sym(botleft);
                let botrcasing = self.sym(botright);
                let botvertex = self.dest(botleft);

                self.set_apex(fliptri, botvertex);
                fliptri.lnext_self();
                self.bond(fliptri, botlcasing);
                let botlsubseg = self.tri_subseg(botleft);
                self.bond_tri_subseg(fliptri, botlsubseg);
                fliptri.lnext_self();
                self.bond(fliptri, botrcasing);
                let botrsubseg = self.tri_subseg(botright);
                self.bond_tri_subseg(fliptri, botrsubseg);

                // Delete the two spliced-out triangles.
                // C: triangledealloc (triangle.c:1196-1202).
                self.tri_dealloc(botleft.tri);
                self.tri_dealloc(botright.tri);
            } else if self.flip_prev_flip(cur) == INSERTVERTEX_MARKER {
                // Restore two triangles that were split into four triangles,
                //   so they are again two triangles.
                let gluetri = fliptri.lprev();
                let mut botright = self.sym(gluetri);
                botright.lnext_self();
                let botrcasing = self.sym(botright);
                let rightvertex = self.dest(botright);

                self.set_org(fliptri, rightvertex);
                self.bond(gluetri, botrcasing);
                let botrsubseg = self.tri_subseg(botright);
                self.bond_tri_subseg(gluetri, botrsubseg);

                // Delete the spliced-out triangle.
                // C: triangledealloc (triangle.c:1196-1202).
                self.tri_dealloc(botright.tri);

                let mut gluetri = self.sym(fliptri);
                if gluetri.tri != DUMMY_TRI {
                    gluetri.lnext_self();
                    let topright = self.dnext(gluetri);
                    let toprcasing = self.sym(topright);

                    self.set_org(gluetri, rightvertex);
                    self.bond(gluetri, toprcasing);
                    let toprsubseg = self.tri_subseg(topright);
                    self.bond_tri_subseg(gluetri, toprsubseg);

                    // Delete the spliced-out triangle.
                    // C: triangledealloc (triangle.c:1196-1202).
                    self.tri_dealloc(topright.tri);
                }

                // This is the end of the list, sneakily encoded.
                self.set_flip_prev_flip(cur, NULL_ROW);
            } else {
                // Undo an edge flip.
                self.unflip(b, fliptri);
            }

            // Go on and process the next transformation.
            self.lastflip = self.flip_prev_flip(cur);
        }
    }

    // ---------------------------------------------------------------------

    /// C: preciselocate (triangle.c:2291-2384). Find a triangle or edge
    /// containing a given point. Begins its search from 'searchtri'. The point
    /// must be strictly to the left of the edge denoted by 'searchtri', or
    /// collinear with that edge and not intersecting it. On completion,
    /// 'searchtri' is a triangle that contains 'searchpoint'. Returns ONVERTEX
    /// if the point lies on an existing vertex ('searchtri' then has that
    /// vertex as origin), ONEDGE if the point lies on a mesh edge ('searchtri'
    /// then has that edge as primary edge), INTRIANGLE if the point lies
    /// strictly inside a triangle, OUTSIDE if the point lies outside the mesh
    /// ('searchtri' then holds an edge of the convex hull that the point is
    /// to the right of). If 'stopatsubsegment' is set, the search stops
    /// (returning OUTSIDE) if it tries to walk through a subsegment. WARNING:
    /// this routine is designed for convex triangulations and will not
    /// generally work after the holes and concavities have been carved (C
    /// comment preserved).
    pub(crate) fn precise_locate(
        &mut self,
        b: &PhaseBehavior,
        searchpoint: (f64, f64),
        searchtri: &mut Otri,
        stopatsubsegment: bool,
    ) -> LocateResult {
        let mut count: i64 = 0;
        // The search point as the predicates see it (C: the vertex pointer).
        let sp = [searchpoint.0, searchpoint.1, 0.0];
        // Where are we?
        let mut forg = self.org(*searchtri);
        let mut fdest = self.dest(*searchtri);
        let mut fapex = self.apex(*searchtri);
        loop {
            // The claim-on-read guard: a foreign claim on the walk's
            // rows parks this walk on null words (the flag is raised
            // by the failed read); bailing here unwinds the item
            // instead of spinning on the same mis-step forever.
            if self.conflict.get() {
                return LocateResult::Outside;
            }
            // Check whether the apex is the point we seek.
            if self.vx_x(fapex) == searchpoint.0 && self.vx_y(fapex) == searchpoint.1 {
                searchtri.lprev_self();
                return LocateResult::OnVertex;
            }
            // Does the point lie on the other side of the line defined by the
            //   triangle edge opposite the triangle's destination?
            let destorient =
                self.counterclockwise(b, self.vertex_coords(forg), self.vertex_coords(fapex), sp);
            // Does the point lie on the other side of the line defined by the
            //   triangle edge opposite the triangle's origin?
            let orgorient =
                self.counterclockwise(b, self.vertex_coords(fapex), self.vertex_coords(fdest), sp);
            let moveleft;
            if destorient > 0.0 {
                if orgorient > 0.0 {
                    // Move left if the inner product of (fapex - searchpoint) and
                    //   (fdest - forg) is positive.  This is equivalent to drawing
                    //   a line perpendicular to the line (forg, fdest) and passing
                    //   through 'fapex', and determining which side of this line
                    //   'searchpoint' falls on.
                    moveleft = (self.vx_x(fapex) - searchpoint.0)
                        * (self.vx_x(fdest) - self.vx_x(forg))
                        + (self.vx_y(fapex) - searchpoint.1) * (self.vx_y(fdest) - self.vx_y(forg))
                        > 0.0;
                } else {
                    moveleft = true;
                }
            } else if orgorient > 0.0 {
                moveleft = false;
            } else {
                // The point we seek must be on the boundary of or inside this
                //   triangle.
                if destorient == 0.0 {
                    searchtri.lprev_self();
                    return LocateResult::OnEdge;
                }
                if orgorient == 0.0 {
                    searchtri.lnext_self();
                    return LocateResult::OnEdge;
                }
                return LocateResult::InTriangle;
            }

            // Move to another triangle.  Leave a trace 'backtracktri' in case
            //   floating-point roundoff or some such bogey causes us to walk
            //   off a boundary of the triangulation.
            let backtracktri = if moveleft {
                fdest = fapex;
                searchtri.lprev()
            } else {
                forg = fapex;
                searchtri.lnext()
            };
            // sym(backtracktri, *searchtri) (triangle.c:2379-2384): the crossing
            //   is taken on the rotated edge the walk leaves through, not on
            //   the incoming handle's primary edge.
            *searchtri = backtracktri;
            self.sym_self(searchtri);

            if self.shared.mesh.phase.checksegments && stopatsubsegment {
                // Check for walking through a subsegment.
                let checkedge = self.tri_subseg(backtracktri);
                if checkedge.ss != DUMMY_SUB {
                    // Go back to the last triangle.
                    *searchtri = backtracktri;
                    return LocateResult::Outside;
                }
            }
            // Check for walking right out of the triangulation.
            if searchtri.tri == DUMMY_TRI {
                // Go back to the last triangle.
                *searchtri = backtracktri;
                return LocateResult::Outside;
            }

            // Each step of the walk moves to a different triangle, so a walk that
            //   has taken more steps than there are triangles is going in circles
            //   Anything short of that is a legitimate walk across a large mesh.
            if count > self.live_tri_count() {
                return LocateResult::Outside;
            }

            fapex = self.apex(*searchtri);
            count += 1;
        }
    }

    // ---------------------------------------------------------------------

    /// C: locate (triangle.c:2427-2541). Find a triangle or edge containing a
    /// given point. Searching begins from one of: the input 'searchtri', a
    /// recently encountered triangle 'recenttri', or from a triangle chosen
    /// from a random sample; the choice is made by determining which triangle's
    /// origin is closest to the point we are searching for. Normally,
    /// 'searchtri' should be a handle on the convex hull of the triangulation.
    /// Returns exactly like preciselocate (C comments preserved in the body).
    pub(crate) fn locate(
        &mut self,
        b: &PhaseBehavior,
        searchpoint: (f64, f64),
        searchtri: &mut Otri,
    ) -> LocateResult {
        let sp = [searchpoint.0, searchpoint.1, 0.0];

        // Record the distance from the suggested starting triangle to the
        //   point we seek.
        let mut torg = self.org(*searchtri);
        let mut searchdist = (searchpoint.0 - self.vx_x(torg)) * (searchpoint.0 - self.vx_x(torg))
            + (searchpoint.1 - self.vx_y(torg)) * (searchpoint.1 - self.vx_y(torg));

        // If a recently encountered triangle has been recorded and has not been
        //   deallocated, test it as a good starting point.
        if let Some(recenttri) = self.search.recenttri {
            if !self.is_dead_tri(recenttri.tri) {
                torg = self.org(recenttri);
                if self.vx_x(torg) == searchpoint.0 && self.vx_y(torg) == searchpoint.1 {
                    *searchtri = recenttri;
                    return LocateResult::OnVertex;
                }
                let dist = (searchpoint.0 - self.vx_x(torg)) * (searchpoint.0 - self.vx_x(torg))
                    + (searchpoint.1 - self.vx_y(torg)) * (searchpoint.1 - self.vx_y(torg));
                if dist < searchdist {
                    *searchtri = recenttri;
                    searchdist = dist;
                }
            }
        }

        // The number of random samples taken is proportional to the cube root of
        //   the number of triangles in the mesh.  The next bit of code assumes
        //   that the number of triangles increases monotonically (or at least
        //   doesn't decrease enough to matter).
        while SAMPLE_FACTOR * self.search.samples * self.search.samples * self.search.samples
            < self.live_tri_count()
        {
            self.search.samples += 1;
        }

        // We'll draw ceiling(samples * TRIPERBLOCK / maxitems) random samples
        //   from each block of triangles (except the first)--until we meet the
        //   sample quota.  The ceiling means that blocks at the end might be
        //   neglected, but I don't care.
        let samplesperblock = (self.search.samples * TRI_PER_BLOCK - 1)
            / self.shared.mesh.triangles.high_water() as i64
            + 1;
        // We'll draw ceiling(samples * itemsfirstblock / maxitems) random samples
        //   from the first block of triangles.
        let mut samplesleft =
            (self.search.samples * self.shared.mesh.triangles.first_block_items() as i64 - 1)
                / self.shared.mesh.triangles.high_water() as i64
                + 1;
        let mut totalsamplesleft = self.search.samples;
        let mut population = self.shared.mesh.triangles.first_block_items() as i64;
        let mut totalpopulation = self.shared.mesh.triangles.high_water() as i64;
        // The block walk (C: sampleblock = (VOID **) *sampleblock); block 0 is
        // the first block, its first item the first fresh row (D4).
        let mut block: u64 = 0;
        while totalsamplesleft > 0 {
            // If we're in the last block, 'population' needs to be corrected.
            if population > totalpopulation {
                population = totalpopulation;
            }
            // Find a pointer to the first triangle in the block: the port's
            // block base id (D4; C: firsttri via alignptr arithmetic).
            let firsttri = self.shared.mesh.triangles.block_base_id(block);
            // Choose 'samplesleft' randomly sampled triangles in this block.
            let mut sampletri = Otri {
                tri: firsttri,
                orient: 0,
            };
            loop {
                sampletri.tri = firsttri + self.random_below(population as u32);
                if !self.is_dead_tri(sampletri.tri) {
                    torg = self.org(sampletri);
                    let dist = (searchpoint.0 - self.vx_x(torg))
                        * (searchpoint.0 - self.vx_x(torg))
                        + (searchpoint.1 - self.vx_y(torg)) * (searchpoint.1 - self.vx_y(torg));
                    if dist < searchdist {
                        *searchtri = sampletri;
                        searchdist = dist;
                    }
                }

                samplesleft -= 1;
                totalsamplesleft -= 1;
                if !(samplesleft > 0 && totalsamplesleft > 0) {
                    break;
                }
            }

            if totalsamplesleft > 0 {
                // The walk to the next block (C: sampleblock = (VOID **)
                // *sampleblock).
                block += 1;
                samplesleft = samplesperblock;
                totalpopulation -= population;
                population = TRI_PER_BLOCK;
            }
        }

        // Where are we?
        torg = self.org(*searchtri);
        let tdest = self.dest(*searchtri);
        // Check the starting triangle's vertices.
        if self.vx_x(torg) == searchpoint.0 && self.vx_y(torg) == searchpoint.1 {
            return LocateResult::OnVertex;
        }
        if self.vx_x(tdest) == searchpoint.0 && self.vx_y(tdest) == searchpoint.1 {
            searchtri.lnext_self();
            return LocateResult::OnVertex;
        }
        // Orient 'searchtri' to fit the preconditions of calling preciselocate().
        let ahead =
            self.counterclockwise(b, self.vertex_coords(torg), self.vertex_coords(tdest), sp);
        if ahead < 0.0 {
            // Turn around so that 'searchpoint' is to the left of the
            //   edge specified by 'searchtri'.
            self.sym_self(searchtri);
        } else if ahead == 0.0 {
            // Check if 'searchpoint' is between 'torg' and 'tdest'.
            if (self.vx_x(torg) < searchpoint.0) == (searchpoint.0 < self.vx_x(tdest))
                && (self.vx_y(torg) < searchpoint.1) == (searchpoint.1 < self.vx_y(tdest))
            {
                return LocateResult::OnEdge;
            }
        }
        self.precise_locate(b, searchpoint, searchtri, false)
    }

    // ---------------------------------------------------------------------

    /// C: checkseg4encroach (triangle.c:1925-1985). Check a subsegment to see
    /// if it is encroached; add it to the list of encroached subsegments if
    /// it is. A subsegment is encroached if there is a vertex in its
    /// diametral lens (the diametral circle with -D); each of the (at most
    /// two) adjoining triangles' apices is tested. Returns the encroached
    /// side mask (1 for the subsegment's own side, +2 for the other side),
    /// allocating a badsubseg row (via the pool bridge) when the mask and
    /// the nobisect gate admit it.
    pub(crate) fn check_seg_for_encroachment(
        &mut self,
        b: &PhaseBehavior,
        testsubseg: Osub,
    ) -> Result<i32, MirFail> {
        let mut encroached = 0;
        let mut sides = 0;

        let eorg = self.subseg_org(testsubseg);
        let edest = self.subseg_dest(testsubseg);
        // The read guard: this check's verdict creates durable work
        // (a FIFO entry that outlives the item), so every row the
        // verdict reads must be pinned for the item's duration. A
        // claim failure here means another worker's in-flight item
        // owns the row: its state is transient and the entry would be
        // justified by state that can still vanish - abort instead
        // of deciding on it. (The org/dest vertex rows are stable
        // once created; the bonded triangle and its apex are the
        // live contamination vectors.)
        if !self.ensure_claimed(POOL_VX, eorg) || !self.ensure_claimed(POOL_VX, edest) {
            return Err(MirFail::Conflict);
        }
        // Check one neighbor of the subsegment.
        let neighbortri = self.subseg_tri(testsubseg);
        // Does the neighbor exist, or is this a boundary edge?
        if neighbortri.tri != DUMMY_TRI {
            if !self.ensure_claimed(POOL_TRI, neighbortri.tri) {
                return Err(MirFail::Conflict);
            }
            sides += 1;
            // Find a vertex opposite this subsegment.
            let eapex = self.apex(neighbortri);
            if !self.ensure_claimed(POOL_VX, eapex) {
                return Err(MirFail::Conflict);
            }
            // Check whether the apex is in the diametral lens of the subsegment
            //   (the diametral circle if `conformdel' is set).
            if self.in_lens_par(
                b,
                self.vertex_coords(eorg),
                self.vertex_coords(edest),
                self.vertex_coords(eapex),
            ) {
                encroached = 1;
            }
        }
        // Check the other neighbor of the subsegment.
        let testsym = testsubseg.sym();
        let neighbortri = self.subseg_tri(testsym);
        // Does the neighbor exist, or is this a boundary edge?
        if neighbortri.tri != DUMMY_TRI {
            if !self.ensure_claimed(POOL_TRI, neighbortri.tri) {
                return Err(MirFail::Conflict);
            }
            sides += 1;
            // Find the other vertex opposite this subsegment.
            let eapex = self.apex(neighbortri);
            if !self.ensure_claimed(POOL_VX, eapex) {
                return Err(MirFail::Conflict);
            }
            // Check whether the apex is in the diametrical lens of the subsegment
            //   (or the diametral circle, if `conformdel' is set).
            if self.in_lens_par(
                b,
                self.vertex_coords(eorg),
                self.vertex_coords(edest),
                self.vertex_coords(eapex),
            ) {
                encroached += 2;
            }
        }

        if encroached != 0 && (b.nobisect == 0 || (b.nobisect == 1 && sides == 2)) {
            // Add the subsegment to the list of encroached subsegments.
            //   Be sure to get the orientation right.
            let encroachedseg = self.bad_subseg_alloc()?;
            if encroached == 1 {
                self.set_bad_sub_seg_enc(encroachedseg, encode_subseg(testsubseg));
                self.set_bad_sub_seg_org(encroachedseg, eorg);
                self.set_bad_sub_seg_dest(encroachedseg, edest);
                self.push_bad_subseg(encroachedseg)?;
            } else {
                self.set_bad_sub_seg_enc(encroachedseg, encode_subseg(testsym));
                self.set_bad_sub_seg_org(encroachedseg, edest);
                self.set_bad_sub_seg_dest(encroachedseg, eorg);
                self.push_bad_subseg(encroachedseg)?;
            }
        }

        Ok(encroached)
    }

    // ---------------------------------------------------------------------

    /// C: testtriangle (triangle.c:2001-2180). Test a triangle for quality
    /// and size: the minimum-angle condition (the angle test against
    /// b.goodangle, plus the aCute max-angle test under the acute feature,
    /// exactly the fork's NO_ACUTE-inverted compile shape), the fixed/area
    /// constraints, and the -u user test. Triangles that aren't up to spec
    /// are added to the bad triangle queue.
    ///
    /// This is the D9 callback site: C's
    /// `b->triunsuitable_user_func(torg, tdest, tapex, area)' is invoked
    /// exactly here, with copied VertexSample values (x, y, marker) and the
    /// computed area; a true (= nonzero) return enqueues the triangle and
    /// returns, exactly like C.
    pub(crate) fn test_triangle(
        &mut self,
        b: &PhaseBehavior,
        testtri: Otri,
    ) -> Result<(), MirFail> {
        let torg = self.org(testtri);
        let tdest = self.dest(testtri);
        let tapex = self.apex(testtri);
        let torg_v = self.vertex_coords(torg);
        let tdest_v = self.vertex_coords(tdest);
        let tapex_v = self.vertex_coords(tapex);
        let dxod = torg_v[0] - tdest_v[0];
        let dyod = torg_v[1] - tdest_v[1];
        let dxda = tdest_v[0] - tapex_v[0];
        let dyda = tdest_v[1] - tapex_v[1];
        let dxao = tapex_v[0] - torg_v[0];
        let dyao = tapex_v[1] - torg_v[1];
        let dxod2 = dxod * dxod;
        let dyod2 = dyod * dyod;
        let dxda2 = dxda * dxda;
        let dyda2 = dyda * dyda;
        let dxao2 = dxao * dxao;
        let dyao2 = dyao * dyao;
        // Find the lengths of the triangle's three edges.
        let apexlen = dxod2 + dyod2;
        let orglen = dxda2 + dyda2;
        let destlen = dxao2 + dyao2;

        let minedge: f64;
        let mut angle: f64;
        let base1: u32;
        let base2: u32;
        let mut tri1: Otri;
        if (apexlen < orglen) && (apexlen < destlen) {
            // The edge opposite the apex is shortest.
            minedge = apexlen;
            // Find the square of the cosine of the angle at the apex.
            angle = dxda * dxao + dyda * dyao;
            angle = angle * angle / (orglen * destlen);
            base1 = torg;
            base2 = tdest;
            tri1 = testtri;
        } else if orglen < destlen {
            // The edge opposite the origin is shortest.
            minedge = orglen;
            // Find the square of the cosine of the angle at the origin.
            angle = dxod * dxao + dyod * dyao;
            angle = angle * angle / (apexlen * destlen);
            base1 = tdest;
            base2 = tapex;
            tri1 = testtri.lnext();
        } else {
            // The edge opposite the destination is shortest.
            minedge = destlen;
            // Find the square of the cosine of the angle at the destination.
            angle = dxod * dxda + dyod * dyda;
            angle = angle * angle / (apexlen * orglen);
            base1 = tapex;
            base2 = torg;
            tri1 = testtri.lprev();
        }

        if b.vararea || b.fixedarea || b.usertest {
            // Check whether the area is larger than permitted.
            let area = 0.5 * (dxod * dyda - dyod * dxda);
            if b.fixedarea && (area > b.maxarea) {
                // Add this triangle to the list of bad triangles.
                self.enqueue_bad_triangle(b, testtri, minedge, tapex, torg, tdest)?;
                return Ok(());
            }

            // Nonpositive area constraints are treated as unconstrained.
            // (C reads areabound(*testtri) twice inside a single chained &&
            // that is already gated on b->vararea; the slot read is pure,
            // so the port reads it once inside the same gate.)
            if b.vararea {
                let areabound = self.tri_area_bound(testtri.tri);
                if (area > areabound) && (areabound > 0.0) {
                    // Add this triangle to the list of bad triangles.
                    self.enqueue_bad_triangle(b, testtri, minedge, tapex, torg, tdest)?;
                    return Ok(());
                }
            }

            if b.usertest {
                // Check whether the user thinks this triangle is too large.
                // D9: the callback receives copied vertex data; D13 lets the
                //   &Behavior plumbing invoke the &mut self method here.
                let org_sample = VertexSample {
                    x: torg_v[0],
                    y: torg_v[1],
                    marker: self.vx_mark(torg),
                };
                let dest_sample = VertexSample {
                    x: tdest_v[0],
                    y: tdest_v[1],
                    marker: self.vx_mark(tdest),
                };
                let apex_sample = VertexSample {
                    x: tapex_v[0],
                    y: tapex_v[1],
                    marker: self.vx_mark(tapex),
                };
                if self.invoke_user_test(org_sample, dest_sample, apex_sample, area) {
                    // Add this triangle to the list of bad triangles.
                    self.enqueue_bad_triangle(b, testtri, minedge, tapex, torg, tdest)?;
                    return Ok(());
                }
            }
        }

        #[cfg(feature = "acute")]
        // find the maximum edge and accordingly the pqr orientation
        // (C aCute fork, triangle.c:2096-2114; C computes `maxedge' but
        // never reads it - a dead store, not mirrored - and reads
        // `maxangle' below for the -U test.)
        let maxangle: f64 = {
            if (apexlen > orglen) && (apexlen > destlen) {
                // The edge opposite the apex is longest.
                // Find the cosine of the angle at the apex.
                (orglen + destlen - apexlen) / (2.0 * (orglen * destlen).sqrt())
            } else if orglen > destlen {
                // The edge opposite the origin is longest.
                // Find the cosine of the angle at the origin.
                (apexlen + destlen - orglen) / (2.0 * (apexlen * destlen).sqrt())
            } else {
                // The edge opposite the destination is longest.
                // Find the cosine of the angle at the destination.
                (apexlen + orglen - destlen) / (2.0 * (apexlen * orglen).sqrt())
            }
        };

        // Check whether the angle is smaller than permitted.
        // The aCute build (C triangle.c:2117-2121) adds the max-angle test;
        // C builds without it when NO_ACUTE is defined, the exact mirror of
        // the crate's `acute` feature (inverted compile switch).
        #[cfg(feature = "acute")]
        let bad = angle > b.goodangle || (maxangle < b.maxgoodangle && b.maxangle != 0.0);
        #[cfg(not(feature = "acute"))]
        let bad = angle > b.goodangle;
        if bad {
            // Use the rules of Miller, Pav, and Walkington to decide that
            //   certain triangles should not be split, even if they have bad
            //   angles.  A skinny triangle is not split if its shortest edge
            //   subtends a small input angle, and both endpoints of the edge
            //   lie on a concentric circular shell.  For convenience, I make
            //   a small adjustment to that rule:  I check if the endpoints
            //   of the edge both lie in segment interiors, equidistant from
            //   the apex where the two segments meet.
            // First, check if both points lie in segment interiors.
            if self.vx_type(base1) == SEGMENT_VERTEX && self.vx_type(base2) == SEGMENT_VERTEX {
                // Check if both points lie in a common segment.  If they do,
                //   the skinny triangle is enqueued to be split as usual.
                let mut testsub = self.tri_subseg(tri1);
                if testsub.ss == DUMMY_SUB {
                    let mut tri2 = tri1;
                    // No common segment.  Find a subsegment that contains
                    //   `torg'.
                    loop {
                        if self.conflict.get() {
                            return Err(MirFail::Conflict);
                        }
                        self.oprev_self(&mut tri1);
                        testsub = self.tri_subseg(tri1);
                        if testsub.ss != DUMMY_SUB {
                            break;
                        }
                    }
                    // Find the endpoints of the containing segment.
                    let org1 = self.segment_org(testsub);
                    let dest1 = self.segment_dest(testsub);
                    // Find a subsegment that contains `tdest'.
                    loop {
                        if self.conflict.get() {
                            return Err(MirFail::Conflict);
                        }
                        self.dnext_self(&mut tri2);
                        testsub = self.tri_subseg(tri2);
                        if testsub.ss != DUMMY_SUB {
                            break;
                        }
                    }
                    // Find the endpoints of the containing segment.
                    let org2 = self.segment_org(testsub);
                    let dest2 = self.segment_dest(testsub);
                    // Check if the two containing segments have an endpoint in common.
                    //   C compares the shared endpoint by coordinate equality
                    //   (REAL loads), mirrored exactly.
                    let mut joinvertex = NULL_ROW;
                    if self.vx_x(dest1) == self.vx_x(org2) && self.vx_y(dest1) == self.vx_y(org2) {
                        joinvertex = dest1;
                    } else if self.vx_x(org1) == self.vx_x(dest2)
                        && self.vx_y(org1) == self.vx_y(dest2)
                    {
                        joinvertex = org1;
                    }
                    if joinvertex != NULL_ROW {
                        // Compute the distance from the common endpoint (of the
                        //   two segments) to each of the endpoints of the shortest
                        //   edge.
                        let x1 = self.vx_x(base1) - self.vx_x(joinvertex);
                        let y1 = self.vx_y(base1) - self.vx_y(joinvertex);
                        let x2 = self.vx_x(base2) - self.vx_x(joinvertex);
                        let y2 = self.vx_y(base2) - self.vx_y(joinvertex);
                        let dist1 = x1 * x1 + y1 * y1;
                        let dist2 = x2 * x2 + y2 * y2;
                        // If the two distances are equal, don't split the triangle.
                        if (dist1 < 1.001 * dist2) && (dist1 > 0.999 * dist2) {
                            // Return now to avoid enqueueing the bad triangle.
                            return Ok(());
                        }
                    }
                }
            }

            // Add this triangle to the list of bad triangles.
            self.enqueue_bad_triangle(b, testtri, minedge, tapex, torg, tdest)?;
        }
        Ok(())
    }

    // ---------------------------------------------------------------------

    /// C: splittriangle (triangle.c:7409-7514). Create a new vertex at a bad
    /// triangle's circumcenter (or, under the aCute build without an area
    /// constraint, at findNewSPLocation's pick), insert it, and maintain the
    /// Delaunay property. C is void; the port's Err carries the pool OOM
    /// bridge and the findNewSPLocation call's Oom through From<Oom> for
    /// Error (D26's rung-2 shape; D16, superseded by stage-1 acute C #43).
    pub(crate) fn split_triangle(&mut self, b: &PhaseBehavior, badtri: u32) -> Result<(), MirFail> {
        let mut badotri = decode(self.bad_tri_poor_tri(badtri));
        let borg = self.org(badotri);
        let bdest = self.dest(badotri);
        let bapex = self.apex(badotri);
        // Make sure that this triangle is still the same triangle it was
        // when it was tested and determined to be of bad quality.
        // Subsequent transformations may have made it a different triangle
        // (triangle.c:7423-7425).
        if !self.is_dead_tri(badotri.tri)
            && borg == self.bad_tri_org(badtri)
            && bdest == self.bad_tri_dest(badtri)
            && bapex == self.bad_tri_apex(badtri)
        {
            let mut errorflag = 0;
            // Create a new vertex at the triangle's circumcenter
            // (triangle.c:7430).
            let newvertex = self.vx_alloc()?;
            // C: #ifndef NO_ACUTE (triangle.c:7432-7441), mirrored as the
            // crate's 'acute' feature - the inverted compile switch,
            // exactly like algorithm/algorithm/quality.rs's testtriangle maxangle block.
            let (xi, eta): (f64, f64);
            #[cfg(feature = "acute")]
            {
                if b.fixedarea || b.vararea || b.usertest {
                    // C: TODO: Acute fails for certain area constraints
                    // (triangle.c:7434).
                    let (x, y, xi_v, eta_v) = self.find_circumcenter(
                        b,
                        self.vertex_coords(borg),
                        self.vertex_coords(bdest),
                        self.vertex_coords(bapex),
                        true,
                    );
                    self.set_vx_x(newvertex, x);
                    self.set_vx_y(newvertex, y);
                    xi = xi_v;
                    eta = eta_v;
                } else {
                    // C: findNewSPLocation(m, b, borg, bdest, bapex,
                    // newvertex, &xi, &eta, 1, badotri) (triangle.c:7437):
                    // the row stays allocated through the call exactly as
                    // C keeps it, the interpolants return as the tuple
                    // (D26), and the Oom of the deletevertex inside
                    // routes through From<Oom> for Error (D26's rung-2
                    // shape).
                    let (xi_v, eta_v) =
                        self.find_new_sp_location(b, borg, bdest, bapex, newvertex, true, badotri)?;
                    xi = xi_v;
                    eta = eta_v;
                }
            }
            #[cfg(not(feature = "acute"))]
            {
                // C: tri_findcircumcenter (triangle.c:7440).
                let (x, y, xi_v, eta_v) = self.find_circumcenter(
                    b,
                    self.vertex_coords(borg),
                    self.vertex_coords(bdest),
                    self.vertex_coords(bapex),
                    true,
                );
                self.set_vx_x(newvertex, x);
                self.set_vx_y(newvertex, y);
                xi = xi_v;
                eta = eta_v;
            }

            // Check whether the new vertex lies on a triangle vertex, or
            // could not be placed at all: a triangle with no area has no
            // circumcenter, and the one computed for it is not finite
            // (triangle.c:7443-7445).
            if !self.vx_x(newvertex).is_finite()
                || !self.vx_y(newvertex).is_finite()
                || (self.vx_x(newvertex) == self.vx_x(borg)
                    && self.vx_y(newvertex) == self.vx_y(borg))
                || (self.vx_x(newvertex) == self.vx_x(bdest)
                    && self.vx_y(newvertex) == self.vx_y(bdest))
                || (self.vx_x(newvertex) == self.vx_x(bapex)
                    && self.vx_y(newvertex) == self.vx_y(bapex))
            {
                // C: the _DEBUG warning printf (triangle.c:7450-7454)
                // compiles out of the pinned oracle build.
                errorflag = 1;
                self.vx_dealloc(newvertex);
            } else {
                // Interpolation of vertex attributes is done in insertvertex
                // method (triangle.c:7458).

                // The new vertex must be in the interior, and therefore is a
                // free vertex with a marker of zero (triangle.c:7460-7461).
                self.vx_set_mark(newvertex, 0);
                self.vx_set_type(newvertex, FREE_VERTEX);

                // Ensure that the handle 'badotri' does not represent the
                // longest edge of the triangle. This ensures that the
                // circumcenter must fall to the left of this edge, so point
                // location will work. (If the angle org-apex-dest exceeds 90
                // degrees, then the circumcenter lies outside the org-dest
                // edge, and eta is negative. Roundoff error might prevent
                // eta from being negative when it should be, so I test eta
                // against xi.) (triangle.c:7465-7471)
                if eta < xi {
                    badotri.lprev_self();
                }

                // Insert the circumcenter, searching from the edge of the
                // triangle, and maintain the Delaunay property of the
                // triangulation (triangle.c:7476-7477).
                let success =
                    self.insert_vertex(b, newvertex, &mut badotri, None, true, true, true)?;
                if success == InsertVertexResult::SuccessfulVertex {
                    if self.steinerleft() > 0 {
                        self.spend_steiner();
                    }
                } else if success == InsertVertexResult::EncroachingVertex {
                    // If the newly inserted vertex encroaches upon a
                    // subsegment, delete the new vertex
                    // (triangle.c:7485-7486).
                    self.undo_vertex(b);
                    self.vx_dealloc(newvertex);
                } else if success == InsertVertexResult::ViolatingVertex {
                    // Failed to insert the new vertex, but some subsegment
                    // was marked as being encroached
                    // (triangle.c:7490-7491).
                    self.vx_dealloc(newvertex);
                } else {
                    // Couldn't insert the new vertex because a vertex is
                    // already there (triangle.c:7493-7494). The _DEBUG
                    // warning printf (triangle.c:7495-7498) compiles out.
                    errorflag = 1;
                    self.vx_dealloc(newvertex);
                }
            }
            if errorflag != 0 {
                // C: the _DEBUG printf block and the precisionerror() call
                // (triangle.c:7505-7511) compile out of the pinned oracle
                // build; the port mirrors the compiled-out branch shape.
            }
        }
        Ok(())
    }

    // ---------------------------------------------------------------------

    /// C: insertsubseg (triangle.c:2573-2601). Create a new subsegment and
    /// insert it between two triangles. The new subsegment is inserted at the
    /// edge described by the handle 'tri'. Its vertices are properly
    /// initialized. The marker 'subsegmark' is applied to the subsegment and, if
    /// appropriate, its vertices. (C passes behavior* b; the body reads mesh
    /// storage only.)
    pub(crate) fn insert_subseg(
        &mut self,
        _b: &PhaseBehavior,
        tri: Otri,
        subsegmark: i32,
    ) -> Result<(), MirFail> {
        let triorg = self.org(tri);
        let tridest = self.dest(tri);
        // Mark vertices if possible.
        if self.vx_mark(triorg) == 0 {
            self.vx_set_mark(triorg, subsegmark);
        }
        if self.vx_mark(tridest) == 0 {
            self.vx_set_mark(tridest, subsegmark);
        }
        // Check if there's already a subsegment here.
        let mut newsubseg = self.tri_subseg(tri);
        if newsubseg.ss == DUMMY_SUB {
            // Make new subsegment and initialize its vertices.
            newsubseg = self.make_subseg()?;
            self.set_subseg_org(newsubseg, tridest);
            self.set_subseg_dest(newsubseg, triorg);
            self.set_segment_org(newsubseg, tridest);
            self.set_segment_dest(newsubseg, triorg);
            // Bond new subsegment to the two triangles it is sandwiched between.
            //   Note that the facing triangle 'oppotri' might be equal to
            //   'dummytri' (outer space), but the new subsegment is bonded to it
            //   all the same.
            self.bond_tri_subseg(tri, newsubseg);
            let oppotri = self.sym(tri);
            newsubseg.sym_self();
            self.bond_tri_subseg(oppotri, newsubseg);
            self.set_sub_mark(newsubseg.ss, subsegmark);
        } else {
            if self.sub_mark(newsubseg.ss) == 0 {
                self.set_sub_mark(newsubseg.ss, subsegmark);
            }
        }
        Ok(())
    }

    // ---------------------------------------------------------------------

    /// C: splitencsegs (triangle.c:7183-7371), the one-item body: the
    /// split of one encroached subsegment (the MT driver owns the queue
    /// walk; 'triflaws' is always true on this path - the pre-phase serial
    /// split ran at phase open with the flag false). C's 'int *status'
    /// out-param is dissolved exactly like the serial fn (D8): the
    /// negative writes raise MirFail::Hard in place.
    #[allow(clippy::too_many_arguments)] // C-parity: the serial signature shape
    pub(crate) fn split_encroached_item(
        &mut self,
        b: &PhaseBehavior,
        triflaws: bool,
        badsub: u32,
    ) -> Result<(), MirFail> {
        let mut currentenc = decode_subseg(self.bad_sub_seg_enc(badsub));
        let eorg = self.subseg_org(currentenc);
        let edest = self.subseg_dest(currentenc);
        // Make sure that this segment is still the same segment it
        // was when it was determined to be encroached. If the
        // segment was enqueued multiple times (because several newly
        // inserted vertices encroached it), it may have already been
        // split (triangle.c:7211-7214).
        if !self.is_dead_subseg(currentenc.ss)
            && eorg == self.bad_sub_seg_org(badsub)
            && edest == self.bad_sub_seg_dest(badsub)
        {
            // To decide where to split a segment, we need to know if
            // the segment shares an endpoint with an adjacent
            // segment. (The concentric-circles rationale of C's
            // comment block, triangle.c:7217-7230.)

            // Is the origin shared with another segment?
            // (triangle.c:7232)
            let mut enctri = self.subseg_tri(currentenc);
            let mut testtri = enctri.lnext();
            let mut testsh = self.tri_subseg(testtri);
            let mut acuteorg = testsh.ss != DUMMY_SUB;
            // Is the destination shared with another segment?
            // (triangle.c:7237)
            testtri.lnext_self();
            testsh = self.tri_subseg(testtri);
            let mut acutedest = testsh.ss != DUMMY_SUB;

            // If we're using Chew's algorithm (rather than
            // Ruppert's) to define encroachment, delete free
            // vertices from the subsegment's diametral circle
            // (triangle.c:7242-7244).
            if !b.conformdel && !acuteorg && !acutedest {
                let mut eapex = self.apex(enctri);
                while self.vx_type(eapex) == FREE_VERTEX
                    && (self.vx_x(eorg) - self.vx_x(eapex)) * (self.vx_x(edest) - self.vx_x(eapex))
                        + (self.vx_y(eorg) - self.vx_y(eapex))
                            * (self.vx_y(edest) - self.vx_y(eapex))
                        < 0.0
                {
                    if self.conflict.get() {
                        return Err(MirFail::Conflict);
                    }
                    self.delete_vertex(b, &mut testtri)?;
                    enctri = self.subseg_tri(currentenc);
                    eapex = self.apex(enctri);
                    testtri = enctri.lprev();
                }
            }

            // Now, check the other side of the segment, if there's a
            // triangle there (triangle.c:7257-7258).
            testtri = self.sym(enctri);
            if testtri.tri != DUMMY_TRI {
                // Is the destination shared with another segment?
                // (triangle.c:7261)
                testtri.lnext_self();
                testsh = self.tri_subseg(testtri);
                let acutedest2 = testsh.ss != DUMMY_SUB;
                acutedest = acutedest || acutedest2;
                // Is the origin shared with another segment?
                // (triangle.c:7266)
                testtri.lnext_self();
                testsh = self.tri_subseg(testtri);
                let acuteorg2 = testsh.ss != DUMMY_SUB;
                acuteorg = acuteorg || acuteorg2;

                // Delete free vertices from the subsegment's
                // diametral circle (triangle.c:7272).
                if !b.conformdel && !acuteorg2 && !acutedest2 {
                    let mut eapex = self.org(testtri);
                    while self.vx_type(eapex) == FREE_VERTEX
                        && (self.vx_x(eorg) - self.vx_x(eapex))
                            * (self.vx_x(edest) - self.vx_x(eapex))
                            + (self.vx_y(eorg) - self.vx_y(eapex))
                                * (self.vx_y(edest) - self.vx_y(eapex))
                            < 0.0
                    {
                        if self.conflict.get() {
                            return Err(MirFail::Conflict);
                        }
                        self.delete_vertex(b, &mut testtri)?;
                        testtri = self.sym(enctri);
                        eapex = self.apex(testtri);
                        testtri.lprev_self();
                    }
                }
            }

            // Use the concentric circles if exactly one endpoint is
            // shared with another adjacent segment
            // (triangle.c:7286-7287).
            let mut split: f64;
            if acuteorg || acutedest {
                let segmentlength = ((self.vx_x(edest) - self.vx_x(eorg))
                    * (self.vx_x(edest) - self.vx_x(eorg))
                    + (self.vx_y(edest) - self.vx_y(eorg)) * (self.vx_y(edest) - self.vx_y(eorg)))
                .sqrt();
                // Find the power of two that most evenly splits the
                // segment. The worst case is a 2:1 ratio between
                // subsegment lengths (triangle.c:7291-7292).
                let mut nearestpoweroftwo = 1.0;
                while segmentlength > 3.0 * nearestpoweroftwo {
                    if self.conflict.get() {
                        return Err(MirFail::Conflict);
                    }
                    nearestpoweroftwo *= 2.0;
                }
                while segmentlength < 1.5 * nearestpoweroftwo {
                    if self.conflict.get() {
                        return Err(MirFail::Conflict);
                    }
                    nearestpoweroftwo *= 0.5;
                }
                // Where do we split the segment? (triangle.c:7300)
                split = nearestpoweroftwo / segmentlength;
                if acutedest {
                    split = 1.0 - split;
                }
            } else {
                // If we're not worried about adjacent segments,
                // split this segment in the middle
                // (triangle.c:7306-7307).
                split = 0.5;
            }

            // Create the new vertex (triangle.c:7311).
            let newvertex = self.vx_alloc()?;
            // Interpolate its coordinate and attributes
            // (triangle.c:7313).
            for i in 0..(2 + self.shared.mesh.input.nextras) as usize {
                if self.conflict.get() {
                    return Err(MirFail::Conflict);
                }
                self.vx_set_real(
                    newvertex,
                    i,
                    self.vx_real(eorg, i)
                        + split * (self.vx_real(edest, i) - self.vx_real(eorg, i)),
                );
            }

            if !b.noexact {
                // Roundoff in the above calculation may yield a
                // 'newvertex' that is not precisely collinear with
                // 'eorg' and 'edest'. Improve collinearity by one
                // step of iterative refinement
                // (triangle.c:7319-7321).
                let mut multiplier = self.counterclockwise(
                    b,
                    self.vertex_coords(eorg),
                    self.vertex_coords(edest),
                    self.vertex_coords(newvertex),
                );
                let divisor = (self.vx_x(eorg) - self.vx_x(edest))
                    * (self.vx_x(eorg) - self.vx_x(edest))
                    + (self.vx_y(eorg) - self.vx_y(edest)) * (self.vx_y(eorg) - self.vx_y(edest));
                if (multiplier != 0.0) && (divisor != 0.0) {
                    multiplier /= divisor;
                    // Watch out for NANs (triangle.c:7327).
                    #[allow(clippy::eq_op)] // C-parity: triangle.c:7328
                    // tests NaN by self-equality,
                    // verbatim.
                    if multiplier == multiplier {
                        self.set_vx_x(
                            newvertex,
                            self.vx_x(newvertex)
                                + multiplier * (self.vx_y(edest) - self.vx_y(eorg)),
                        );
                        self.set_vx_y(
                            newvertex,
                            self.vx_y(newvertex)
                                + multiplier * (self.vx_x(eorg) - self.vx_x(edest)),
                        );
                    }
                }
            }

            self.vx_set_mark(newvertex, self.sub_mark(currentenc.ss));
            self.vx_set_type(newvertex, SEGMENT_VERTEX);
            // Check whether the new vertex lies on an endpoint
            // (triangle.c:7337).
            if (self.vx_x(newvertex) == self.vx_x(eorg) && self.vx_y(newvertex) == self.vx_y(eorg))
                || (self.vx_x(newvertex) == self.vx_x(edest)
                    && self.vx_y(newvertex) == self.vx_y(edest))
            {
                // C: TODO: Precision error: splitencsegs() - Ran out
                // of precision at (newvertex)
                // (triangle.c:7340-7341).
                return Err(MirFail::Hard(Error::SegmentRecovery(
                    SegmentRecoveryKind::Split,
                )));
            }
            // Insert the splitting vertex. This should always
            // succeed (triangle.c:7345).
            let success = self.insert_vertex(
                b,
                newvertex,
                &mut enctri,
                Some(&mut currentenc),
                true,
                triflaws,
                false,
            )?;
            if self.cyclefail() {
                // MT remap of triangle.c:7348's cycle bail: the
                // flag is item-local and unwinds as a conflict
                // (the abort rolls the walk back; the item retries
                // on the committed state).
                return Err(MirFail::Conflict);
            }
            if (success != InsertVertexResult::SuccessfulVertex)
                && (success != InsertVertexResult::EncroachingVertex)
            {
                // C: TODO: Internal error: splitencsegs() - Failure
                // to split a segment (triangle.c:7353-7354).
                return Err(MirFail::Hard(Error::SegmentRecovery(
                    SegmentRecoveryKind::Split,
                )));
            }
            if self.steinerleft() > 0 {
                self.spend_steiner();
            }
            // Check the two new subsegments to see if they're
            // encroached (triangle.c:7361). C stores both masks into
            // the unread local 'dummy' (triangle.c:7362, 7364); the
            // port drops the dead stores (D17).
            self.check_seg_for_encroachment(b, currentenc)?;
            self.next_subseg_self(&mut currentenc);
            self.check_seg_for_encroachment(b, currentenc)?;
        }

        self.dealloc_bad_subseg(badsub);
        Ok(())
    }
}
