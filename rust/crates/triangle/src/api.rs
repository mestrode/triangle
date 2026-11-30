//! The public entry points and the owned Mesh handle (ADR 0004,
//! section 5.3): the idiomatic mirror of the surviving surface of
//! triangle_api.c (triangulate, Mesh::load_mesh / refine / output /
//! statistics / quality / check_mesh / check_delaunay /
//! memory_bytes) plus the public MeshOutput, Statistics, Quality,
//! BoundingBox types. Each method cites its C entry point; the
//! context pointer of C becomes owned values (D8); since rung 2 the
//! core raises the public Error variants at its sites (error.rs, ADR
//! 0004 section 6) and this boundary receives them directly, exactly
//! where triangle_api.c inspects returned statuses.
//!
//! The entry points own their options validation, input validation
//! and pool-geometry construction; triangulate runs the full
//! triangle_mesh_create sequence through the landed core
//! (transfernodes, delaunay, formskeleton, carveholes,
//! enforcequality, highorder) and load_mesh runs the full
//! triangle_mesh_load sequence (transfernodes, reconstruct, the
//! load-era gates). No scaffolding sites remain: the stage-1 surface
//! is wired end to end. output runs the
//! ioarray writers through the triangle_mesh_copy lift (the ioarrays
//! part-2 PR); the triangle_write_* and triangle_read_* file surface
//! (triangle_api.c:437-555) landed with the I/O phase.

use crate::error::Error;
use crate::input::{Hole, MeshInput, Point2, Region};
use crate::mesh::handles::NULL_ROW;
use crate::mesh::pool::WordPool;
use crate::options::{Behavior, Options};

/// The output half of the C triangleio surface (ADR 0004 section 5.2),
/// produced by Mesh::output (the triangle_mesh_copy lift,
/// triangle_api.c:362). Owned values, no libc types.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MeshOutput {
    /// C pointlist as it leaves writenodes (numbered).
    pub points: Vec<Point2>,
    /// C pointmarkerlist.
    pub point_markers: Vec<i32>,
    /// C pointattributelist, flat.
    pub point_attributes: Vec<f64>,
    pub attributes_per_point: usize,
    /// C trianglelist, flat corners.
    pub elements: Vec<i32>,
    /// C numberofcorners: (order + 1) * (order + 2) / 2.
    pub corners: usize,
    /// C triangleattributelist, flat.
    pub element_attributes: Vec<f64>,
    pub attributes_per_element: usize,
    /// C segmentlist (C numberofsegments derives from the length).
    pub segments: Vec<[i32; 2]>,
    /// C segmentmarkerlist.
    pub segment_markers: Vec<i32>,
    /// C numberofholes / numberofregions (the m->holes / m->regions
    /// stores, triangle_api.c:404-405). The lists themselves are the
    /// commented-out input passthrough in C (triangle_api.c:407-408)
    /// and stay empty; the !poly arm NULLs them in C (409-412).
    pub number_of_holes: usize,
    pub number_of_regions: usize,
    /// C edgelist, two ints per edge (Mesh::output(edges: true)).
    pub edges: Vec<[i32; 2]>,
    /// C edgemarkerlist.
    pub edge_markers: Vec<i32>,
    /// C neighborlist, three ints per element (Mesh::output(neighbors:
    /// true), the transliterated writeneighbors).
    pub neighbors: Vec<i32>,
}

/// The statistics surface (ADR 0004 sections 5.3/5.5): the mirror of
/// C's struct statistics (triangle_api.h), filled by Mesh::statistics
/// (triangle_mesh_statistics) with the exact C counters once the core
/// modules that move them land.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Statistics {
    pub vertices: usize,
    pub undeads: usize,
    pub triangles: usize,
    pub hullsize: usize,
    pub subsegs: usize,
    pub edges: usize,
    pub bounds: BoundingBox,
}

/// C struct rect (triangle_api.h) as it rides statistics bounds.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BoundingBox {
    pub xmin: f64,
    pub ymin: f64,
    pub xmax: f64,
    pub ymax: f64,
}

/// The quality surface (ADR 0004 sections 5.3/5.5): the mirror of
/// C's struct quality (triangle.h:568-576), filled by Mesh::quality
/// (triangle_mesh_quality, which is quality_statistics) with exact C
/// arithmetic once algorithm/algorithm/quality.rs lands.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quality {
    pub shortest: f64,
    pub longest: f64,
    pub smallest_area: f64,
    pub biggest_area: f64,
    pub smallest_angle: f64,
    pub biggest_angle: f64,
    pub min_altitude: f64,
    pub worst_aspect: f64,
    /// C angletable[18].
    pub angle_table: [usize; 18],
    /// C aspecttable[16].
    pub aspect_table: [usize; 16],
}

impl Default for Quality {
    fn default() -> Quality {
        Quality {
            shortest: 0.0,
            longest: 0.0,
            smallest_area: 0.0,
            biggest_area: 0.0,
            smallest_angle: 0.0,
            biggest_angle: 0.0,
            min_altitude: 0.0,
            worst_aspect: 0.0,
            angle_table: [0; 18],
            aspect_table: [0; 16],
        }
    }
}

/// The owned mesh handle (ADR 0004 section 5.3): owns the pools, the
/// row shapes, the normalized Behavior and the run state of the
/// transliterated core - the parts C splits between context, mesh and
/// behavior (D8: TRI_NULL and the null-context checks dissolve).
///
/// The surface is frozen so the stage-1 core tickets fill it without
/// churn; every entry point is wired: triangulate and load_mesh run
/// their full C sequences, output runs the ioarray writers.
///
/// Interior note (serial-era bridge): the frozen `&self` check and
/// statistics surface needs to run the 1:1 transliterations of
/// checkmesh/checkdelaunay/quality_statistics, whose C bodies write
/// through context state (the predicate counters on the core mesh, the
/// noexact save/restore on the behavior). The two owned fields ride
/// RefCell so the frozen signatures can borrow them mutably for the
/// duration of one call; no public method re-enters (a check never
/// calls back into the surface, and the Unsuitable callback receives
/// copied values only, D9), so the runtime borrows never overlap. This
/// rides until the MT milestone (ADR 0005, ticket #12) reworks the
/// counters and the callback storage for the Send + Sync &self surface
/// its reentrancy ruling demands (the same rework that replaces the
/// D13 RefCell on the Behavior).
pub struct Mesh {
    pub(crate) core: std::cell::RefCell<crate::mesh::Mesh>,
    pub(crate) behavior: std::cell::RefCell<Behavior>,
}

impl Mesh {
    /// The private access interface of the Mesh facade, borrow
    /// pattern 1 of 3 (issue #80): the behavior mutably and the core
    /// behind a RefMut, the borrow shape of create, load, check_mesh
    /// and check_delaunay, whose C bodies write through context
    /// state (transfernodes' behavior stores, the checkers' noexact
    /// save/restore). This is the one place outside the tests that
    /// borrows the two RefCells of D15, the serial-era interior
    /// bridge of the api.rs facade. D15 is unchanged by this
    /// concentration: the RefCell borrow stays the loud reentrancy
    /// guard of the frozen &self surface, and a re-entrant call
    /// under a held borrow panics at the borrow exactly like the
    /// inline borrows did. MT intent (ADR 0005 section 8, the ADR
    /// 0004 hand-offs): when the Send + Sync rework lands, the claim
    /// and synchronization discipline swaps in behind this one
    /// interface, superseding D15 as already recorded. No MT
    /// scaffolding rides here: the swap-in is the MT milestone's
    /// own work.
    fn with_parts_mut<R, F>(&self, run: F) -> R
    where
        F: FnOnce(&mut Behavior, std::cell::RefMut<'_, crate::mesh::Mesh>) -> R,
    {
        let mut behavior = self.behavior.borrow_mut();
        let core = self.core.borrow_mut();
        run(&mut behavior, core)
    }

    /// The private access interface of the Mesh facade, borrow
    /// pattern 2 of 3 (issue #80): the behavior immutably and the
    /// core behind a RefMut, the borrow shape of refine, output, the
    /// six write_* file wrappers and quality, whose C bodies read the
    /// behavior while the transliterated writers number, marshal and
    /// format through the core. This is the one place outside the
    /// tests that borrows the two RefCells of D15, the serial-era
    /// interior bridge of the api.rs facade. D15 is unchanged by this
    /// concentration: the RefCell borrow stays the loud reentrancy
    /// guard of the frozen &self surface, and a re-entrant call
    /// under a held borrow panics at the borrow exactly like the
    /// inline borrows did. MT intent (ADR 0005 section 8, the ADR
    /// 0004 hand-offs): when the Send + Sync rework lands, the claim
    /// and synchronization discipline swaps in behind this one
    /// interface, superseding D15 as already recorded. No MT
    /// scaffolding rides here: the swap-in is the MT milestone's
    /// own work.
    fn with_core_mut<R, F>(&self, run: F) -> R
    where
        F: FnOnce(&Behavior, std::cell::RefMut<'_, crate::mesh::Mesh>) -> R,
    {
        let behavior = self.behavior.borrow();
        let core = self.core.borrow_mut();
        run(&behavior, core)
    }

    /// The private access interface of the Mesh facade, borrow
    /// pattern 3 of 3 (issue #80): the behavior immutably and the
    /// core behind a Ref, the read-only borrow shape of statistics
    /// and memory_bytes, whose C bodies only read through the
    /// context. This is the one place outside the tests that borrows
    /// the two RefCells of D15, the serial-era interior bridge of the
    /// api.rs facade. D15 is unchanged by this concentration: the
    /// RefCell borrow stays the loud reentrancy guard of the frozen
    /// &self surface, and a re-entrant call under a held borrow
    /// panics at the borrow exactly like the inline borrows did. MT
    /// intent (ADR 0005 section 8, the ADR 0004 hand-offs): when the
    /// Send + Sync rework lands, the claim and synchronization
    /// discipline swaps in behind this one interface, superseding
    /// D15 as already recorded. No MT scaffolding rides here: the
    /// swap-in is the MT milestone's own work.
    fn with_parts<R, F>(&self, run: F) -> R
    where
        F: FnOnce(&Behavior, std::cell::Ref<'_, crate::mesh::Mesh>) -> R,
    {
        let behavior = self.behavior.borrow();
        let core = self.core.borrow();
        run(&behavior, core)
    }
}

impl Mesh {
    /// The pool-geometry construction shared by triangulate and
    /// load_mesh: the mesh-init sequence over a validated Behavior and
    /// a checked input (C: the triangleinit of triangle_context_create
    /// plus the transfernodes-fed counters; nextras/eextras come from
    /// the input exactly where transfernodes assigns them in C).
    fn construct(
        behavior: Behavior,
        input: &MeshInput,
        eextras_attribs: usize,
    ) -> Result<Mesh, Error> {
        let invertices = input.points.len() as i32;
        let nextras = input.attributes_per_point as i32;
        let eextras = (input.attributes_per_element + eextras_attribs) as i32;
        let core = crate::mesh::Mesh::new(&behavior, invertices, 2, nextras, eextras)
            .map_err(Error::from)?;
        Ok(Mesh {
            core: std::cell::RefCell::new(core),
            behavior: std::cell::RefCell::new(behavior),
        })
    }

    /// triangle_mesh_create's core sequence (triangle_api.c:200-256):
    /// everything after the shell's validation and pool construction.
    /// C opens with a TRI_FAILURE when the mesh already has triangles
    /// (triangle_api.c:195-197); the port reaches this sequence only
    /// on a freshly constructed mesh, where the triangle count is
    /// necessarily zero, so the check is unobservable and dissolves.
    fn create(&self, input: &MeshInput) -> Result<(), Error> {
        Self::with_parts_mut(self, |behavior, mut core| {
            // C: transfernodes (triangle_api.c:200-202) and the status
            // check (204-206). The owned MeshInput fields arrive exactly
            // where C hands its triangleio pointers to transfernodes; the
            // marker-list Option mirrors C's NULL-vs-present branch.
            crate::io::arrays::transfer_nodes(
                &mut core,
                behavior,
                &input.points,
                &input.point_attributes,
                point_marker_list(input),
                input.points.len() as i32,
                input.attributes_per_point as i32,
            )?;
            // C: m->steinerleft = b->steiner (triangle_api.c:208). The
            // construct path already stored the same value (Mesh::new
            // mirrors triangle_context_create:35, before any core call
            // runs), so the store is idempotent; kept for the 1:1 walk.
            core.steinerleft = behavior.steiner;
            // C: m->hullsize = delaunay(m, b) (triangle_api.c:209).
            core.sizes.hullsize = crate::algorithm::delaunay::delaunay(&mut core, behavior)?;
            // C: the three infvertex NULL stores (triangle_api.c:213-215),
            // already the RefCell bridge's construction shape.
            core.infinite.infvertex1 = NULL_ROW;
            core.infinite.infvertex2 = NULL_ROW;
            core.infinite.infvertex3 = NULL_ROW;
            if behavior.usesegments {
                // C: m->checksegments = 1 (triangle_api.c:218).
                core.phase.checksegments = true;
                // C: formskeleton (triangle_api.c:221-222) and the status
                // check (223-225); the owned [i32; 2] pairs flatten into
                // C's flat segmentlist at the call site.
                crate::algorithm::segments::form_skeleton(
                    &mut core,
                    behavior,
                    &flat_segmentlist(input)?,
                    segment_marker_list(input),
                    input.segments.len() as i32,
                )?;
            }
            if behavior.poly && core.triangles.live_count() > 0 {
                // C: the m->holes / m->regions stores (triangle_api.c:
                // 229-230) and carveholes (233).
                core.input.holes = input.holes.len() as i32;
                core.input.regions = input.regions.len() as i32;
                crate::algorithm::segments::carve_holes(
                    &mut core,
                    behavior,
                    &input.holes,
                    &input.regions,
                )?;
            } else {
                // C: without a PSLG there can be no holes or regional
                // attributes; zeroed to avoid an accidental free() later
                // (triangle_api.c:238-239; the owned input makes the free
                // impossible, the zero stores stay verbatim).
                core.input.holes = 0;
                core.input.regions = 0;
            }
            if behavior.quality && core.triangles.live_count() > 0 {
                // C: enforcequality (triangle_api.c:245) and the status
                // check (246-248). C's CDT_ONLY compile gate around the
                // block has no port flag; b->quality is the whole
                // condition here.
                if behavior.threads > 1 || crate::parallel::engine::test_force_mt() {
                    crate::parallel::engine::enforce_quality_mt(&mut core, behavior)?;
                } else {
                    crate::algorithm::refine::enforce_quality(&mut core, behavior)?;
                }
            }
            // C: the m->edges writer (triangle_api.c:252-253).
            core.sizes.edges = (3 * core.triangles.live_count() as i64 + core.sizes.hullsize) / 2;
            if behavior.order > 1 {
                // C: highorder (triangle_api.c:255-256).
                crate::algorithm::refine::high_order(&mut core, behavior)?;
            }
            Ok(())
        })
    }

    /// triangle_mesh_load's core sequence (triangle_api.c:285-330):
    /// everything after the shell's validation and pool construction.
    /// C opens with a TRI_FAILURE when the mesh already has triangles
    /// (triangle_api.c:276-279); load_mesh reaches this sequence only
    /// on a freshly constructed owned mesh, where the triangle count
    /// is necessarily zero, so the check is unobservable and dissolves
    /// over the owned context (D8) - the same dissolution Mesh::create
    /// records for its twin check (triangle_api.c:195-197).
    fn load(&self, input: &MeshInput) -> Result<(), Error> {
        Self::with_parts_mut(self, |behavior, mut core| {
            // C: transfernodes (triangle_api.c:285-287) and the status
            // check (289-291): the owned MeshInput fields arrive exactly
            // where C hands its triangleio pointers to transfernodes, and
            // the TRI_INPUT raise propagates through the Result channel
            // (rung 2, D8, the Mesh::create pattern).
            crate::io::arrays::transfer_nodes(
                &mut core,
                behavior,
                &input.points,
                &input.point_attributes,
                point_marker_list(input),
                input.points.len() as i32,
                input.attributes_per_point as i32,
            )?;
            // C: m->hullsize = reconstruct(...) (triangle_api.c:293-299).
            // The owned [i32; 2] pairs flatten into C's flat segmentlist
            // at the call site (the Mesh::create pattern);
            // in->numberoftriangles derives from the flat corner list
            // exactly where the C caller passes its reader count.
            core.sizes.hullsize = crate::algorithm::segments::reconstruct(
                &mut core,
                behavior,
                &input.elements,
                &input.element_attributes,
                &input.triangle_areas,
                input
                    .elements
                    .len()
                    .checked_div(input.corners_per_element)
                    .unwrap_or(0) as i32,
                input.corners_per_element as i32,
                input.attributes_per_element as i32,
                &flat_segmentlist(input)?,
                segment_marker_list(input),
                input.segments.len() as i32,
            )? as i64;
            // C: the hullsize < 0 check (triangle_api.c:301-303) returns
            // the raw code; reconstruct's only negative rider is TRI_INPUT
            // (triangle.c:5522, 5573, 5664; algorithm/segments.rs raises at the
            // three sites), so this C mirror is defensively unreachable -
            // kept for the 1:1 walk, raising the public variant directly
            // exactly where C returns it (D8).
            if core.sizes.hullsize < 0 {
                return Err(Error::Input("invalid input (TRI_INPUT)".to_string()));
            }
            // C: the three infvertex NULL stores (triangle_api.c:305-309),
            // the same construction-shape stores Mesh::create makes.
            core.infinite.infvertex1 = NULL_ROW;
            core.infinite.infvertex2 = NULL_ROW;
            core.infinite.infvertex3 = NULL_ROW;
            if behavior.usesegments {
                // C: m->checksegments = 1 (triangle_api.c:311-313). Load
                // does NOT call formskeleton: the segments arrive through
                // reconstruct itself, only the flag flips here.
                core.phase.checksegments = true;
            }
            if behavior.poly && core.triangles.live_count() > 0 {
                // C: the m->holes / m->regions stores (triangle_api.c:
                // 315-317): the counts of the input lists, kept for the
                // writers exactly like C keeps them.
                core.input.holes = input.holes.len() as i32;
                core.input.regions = input.regions.len() as i32;
            } else {
                // C: without a PSLG there can be no holes or regional
                // attributes; zeroed to avoid an accidental free() later
                // (triangle_api.c:318-324; the owned input makes the free
                // impossible, the zero stores stay verbatim).
                core.input.holes = 0;
                core.input.regions = 0;
            }
            // C: the m->edges writer (triangle_api.c:326-327).
            core.sizes.edges = (3 * core.triangles.live_count() as i64 + core.sizes.hullsize) / 2;
            // C: return status (triangle_api.c:329). No delaunay, no
            // carveholes, no enforcequality here: the load stops after the
            // edges writer; Mesh::refine owns the quality pass, and the
            // CLI calls both in C's order (main.c:44-52).
            Ok(())
        })
    }
}

/// C in->pointmarkerlist as transfernodes reads it: the empty list is
/// C's NULL list (no markers; every vertex defaults its marker to
/// zero).
fn point_marker_list(input: &MeshInput) -> Option<&[i32]> {
    if input.point_markers.is_empty() {
        None
    } else {
        Some(&input.point_markers)
    }
}

/// C in->segmentmarkerlist as formskeleton reads it: the empty list is
/// C's NULL list (no markers).
fn segment_marker_list(input: &MeshInput) -> Option<&[i32]> {
    if input.segment_markers.is_empty() {
        None
    } else {
        Some(&input.segment_markers)
    }
}

/// C's flat in->segmentlist: the owned [i32; 2] pairs flattened in
/// input order. The try_reserve_exact mirrors the trimalloc rule: an
/// allocation failure funnels to Error::OutOfMemory.
fn flat_segmentlist(input: &MeshInput) -> Result<Vec<i32>, Error> {
    let mut flat: Vec<i32> = Vec::new();
    flat.try_reserve_exact(input.segments.len() * 2)
        .map_err(|_| Error::OutOfMemory)?;
    for seg in &input.segments {
        flat.push(seg[0]);
        flat.push(seg[1]);
    }
    Ok(flat)
}

/// triangle_mesh_create (triangle_api.c:181). The shell owns its
/// opening (options and input validation, the pool geometry); the
/// Mesh::create helper then runs C's core sequence - transfernodes,
/// the steinerleft store, delaunay, the infvertex NULLs, the
/// usesegments/formskeleton gate, the poly/carveholes gate, the
/// quality/enforcequality gate, the m->edges writer, highorder
/// (triangle_api.c:200-256) - and triangulate returns the live mesh.
pub fn triangulate(options: Options, input: &MeshInput) -> Result<Mesh, Error> {
    let behavior = options.validate()?;
    input.check(behavior.firstnumber)?;
    // -A with a PSLG earns the extra element attribute (the
    // regionattrib slot of initializetrisubpools).
    let region_extra = usize::from(behavior.regionattrib);
    let mesh = Mesh::construct(behavior, input, region_extra)?;
    mesh.create(input)?;
    Ok(mesh)
}

impl Mesh {
    /// triangle_mesh_load (triangle_api.c:262-330). Calling it
    /// implies the refine path in C's API (the -r flow: the CLI
    /// reconstructs the mesh here, then runs Mesh::refine, main.c:
    /// 44-52); the opening validation and pool geometry are the
    /// triangulate shell's. C's context NULL check (triangle_api.c:
    /// 269-271) dissolves over the owned API (D8), and so does the
    /// "Mesh already created" TRI_FAILURE (276-279): the port
    /// constructs a fresh owned Mesh for the load, whose triangle
    /// count is necessarily zero at the entry - the same ownership
    /// dissolution Mesh::create records for its twin check
    /// (triangle_api.c:195-197).
    pub fn load_mesh(options: Options, input: &MeshInput) -> Result<Mesh, Error> {
        let behavior = options.validate()?;
        input.check(behavior.firstnumber)?;
        let region_extra = usize::from(behavior.regionattrib);
        let mesh = Mesh::construct(behavior, input, region_extra)?;
        mesh.load(input)?;
        Ok(mesh)
    }

    /// triangle_mesh_refine (triangle_api.c:332-359): enforcequality
    /// over the loaded mesh. C gates on b->quality with triangles in
    /// the mesh (triangle_api.c:347), receives enforcequality's Error
    /// directly (rung 2: the core raises the public variants at its
    /// sites), and - with a good result - refreshes m->edges inside
    /// the gate (triangle_api.c:354-355, the (3 * items + hullsize)
    /// / 2 arithmetic).
    pub fn refine(&mut self) -> Result<(), Error> {
        Self::with_core_mut(self, |behavior, mut core| {
            if behavior.quality && core.triangles.live_count() > 0 {
                if behavior.threads > 1 || crate::parallel::engine::test_force_mt() {
                    crate::parallel::engine::enforce_quality_mt(&mut core, behavior)?;
                } else {
                    crate::algorithm::refine::enforce_quality(&mut core, behavior)?;
                }
                core.sizes.edges =
                    (3 * core.triangles.live_count() as i64 + core.sizes.hullsize) / 2;
            }
            Ok(())
        })
    }

    /// triangle_mesh_copy (triangle_api.c:362-428): the marshalled
    /// output. C opens with its context NULL check (370-375), which
    /// dissolves over the owned mesh (D8), then stores the count
    /// fields (377-391) and runs the array writers in C order:
    /// writenodes (393-395), writeelements (397-398, always), the
    /// poly || convex gate's writepoly and hole/region stores
    /// (400-413), writeedges under the edges arg (415-417),
    /// writeneighbors under the neighbors arg (419-421) and the
    /// pointmarker restore (423-425). The count-only stores have no
    /// frozen MeshOutput field: the owned lists derive
    /// numberofpoints / numberoftriangles /
    /// numberofpointattributes / numberoftriangleattributes /
    /// numberofcorners, and numberofedges (386) / numberofsegments
    /// (387-391) leave through C's separate count fields only, so
    /// they stay derivable (the edge list carries its own length,
    /// the segment list likewise).
    pub fn output(&self, edges: bool, neighbors: bool) -> Result<MeshOutput, Error> {
        Self::with_core_mut(self, |behavior, mut core| {
            // C: the count stores (triangle_api.c:377-391).
            let mut out = MeshOutput {
                attributes_per_point: core.input.nextras as usize,
                // C: numberofcorners (triangle_api.c:384).
                corners: ((behavior.order + 1) * (behavior.order + 2) / 2) as usize,
                attributes_per_element: core.input.eextras as usize,
                ..MeshOutput::default()
            };
            // C: writenodes (triangle_api.c:393-395), the numbering
            // writer (it writes the vertex numbers over the marks,
            // triangle.c:7823).
            crate::io::marshal::write_nodes(
                &mut core,
                behavior,
                &mut out.points,
                &mut out.point_attributes,
                &mut out.point_markers,
            )?;
            // C: always write elements (triangle_api.c:397-398).
            crate::io::marshal::write_elements(
                &mut core,
                behavior,
                &mut out.elements,
                &mut out.element_attributes,
            )?;
            // C: the poly || convex gate (triangle_api.c:400-402): the -c
            // switch causes a PSLG to be written even if none was read.
            if behavior.poly || behavior.convex {
                crate::io::marshal::write_poly(
                    &mut core,
                    behavior,
                    &mut out.segments,
                    &mut out.segment_markers,
                )?;
                // C: the m->holes / m->regions stores (triangle_api.c:
                // 404-405).
                out.number_of_holes = core.input.holes as usize;
                out.number_of_regions = core.input.regions as usize;
                // C: the -p arm is the commented-out input passthrough
                // (triangle_api.c:406-408, upstream's own TODO) and the
                // !poly arm NULLs the lists (409-412); the owned lists
                // stay empty in both arms, exactly the C shape.
            }
            // C: the edges gate (triangle_api.c:415-417).
            if edges {
                crate::io::marshal::write_edges(
                    &mut core,
                    behavior,
                    &mut out.edges,
                    &mut out.edge_markers,
                )?;
            }
            // C: the neighbors gate (triangle_api.c:419-421).
            if neighbors {
                crate::io::marshal::write_neighbors(&mut core, behavior, &mut out.neighbors)?;
            }
            // C: the pointmarker restore (triangle_api.c:423-425), gated
            // on the marker list existing: writenodes wrote the vertex
            // numbers over the marks and the original markers left in
            // the list, so they go back exactly here (-B leaves the
            // list empty and the numbers on the marks, C's NULL arm).
            if !out.point_markers.is_empty() {
                crate::input::restore_point_markers(&mut core, behavior, &out.point_markers);
            }
            Ok(out)
        })
    }

    // ------------------------------------------------------------------
    // The file surface of triangle_api.c (437-555): the write wrappers
    // here, the read wrappers at module scope below. The context NULL
    // checks dissolve over the owned mesh (D8); the FILE* parameter
    // becomes the writer; the writers' unchecked fprintf return values
    // surface as io::Result at the io/marshal.rs seam and funnel into
    // Error::Io exactly where triangle_api.c returns the TRI_* code.
    // ------------------------------------------------------------------

    /// triangle_write_nodes (triangle_api.c:437-445).
    pub fn write_nodes(&self, w: &mut dyn std::io::Write) -> Result<(), Error> {
        Self::with_core_mut(self, |behavior, mut core| {
            crate::io::marshal::file_write_nodes(&mut core, behavior, w).map_err(Error::Io)
        })
    }

    /// triangle_write_elements (triangle_api.c:446-454).
    pub fn write_elements(&self, w: &mut dyn std::io::Write) -> Result<(), Error> {
        Self::with_core_mut(self, |behavior, mut core| {
            crate::io::marshal::file_write_elements(&mut core, behavior, w).map_err(Error::Io)
        })
    }

    /// triangle_write_poly (triangle_api.c:455-465): C's holelist /
    /// regionlist pointer pairs with their counts become the owned
    /// slices.
    pub fn write_poly(
        &self,
        w: &mut dyn std::io::Write,
        holelist: &[Hole],
        regionlist: &[Region],
    ) -> Result<(), Error> {
        Self::with_core_mut(self, |behavior, mut core| {
            crate::io::marshal::file_write_poly(&mut core, behavior, w, holelist, regionlist)
                .map_err(Error::Io)
        })
    }

    /// triangle_write_edges (triangle_api.c:466-474).
    pub fn write_edges(&self, w: &mut dyn std::io::Write) -> Result<(), Error> {
        Self::with_core_mut(self, |behavior, mut core| {
            crate::io::marshal::file_write_edges(&mut core, behavior, w).map_err(Error::Io)
        })
    }

    /// triangle_write_neighbors (triangle_api.c:475-483).
    pub fn write_neighbors(&self, w: &mut dyn std::io::Write) -> Result<(), Error> {
        Self::with_core_mut(self, |behavior, mut core| {
            crate::io::marshal::file_write_neighbors(&mut core, behavior, w).map_err(Error::Io)
        })
    }

    /// triangle_write_eps (triangle_api.c:484-492).
    pub fn write_eps(&self, w: &mut dyn std::io::Write) -> Result<(), Error> {
        Self::with_core_mut(self, |behavior, mut core| {
            crate::io::marshal::file_write_eps(&mut core, behavior, w).map_err(Error::Io)
        })
    }

    /// triangle_mesh_statistics (triangle_api.c:111). The mirror of
    /// the C field copy: C reads m->vertices.items, undeads,
    /// triangles.items, hullsize, edges, subsegs (b->poly || b->refine)
    /// and the bounds; the port reads the landed core fields (the pool
    /// live counts are C items, the counters landed with the core).
    pub fn statistics(&self) -> Statistics {
        Self::with_parts(self, |behavior, core| {
            Statistics {
                vertices: core.vertices.live_count() as usize,
                undeads: core.sizes.undeads as usize,
                triangles: core.triangles.live_count() as usize,
                hullsize: core.sizes.hullsize as usize,
                // C's writer of m->edges is (3 * triangles.items +
                // hullsize) / 2, computed in the
                // triangle_mesh_create/load_mesh/refine entry points
                // (triangle_api.c:252-253, 326-327, 354-355). All three
                // writers are landed (Mesh::create, Mesh::load,
                // Mesh::refine).
                edges: core.sizes.edges as usize,
                subsegs: if behavior.poly || behavior.refine {
                    core.subsegs.live_count() as usize
                } else {
                    0
                },
                bounds: BoundingBox {
                    xmin: core.bounds.xmin,
                    ymin: core.bounds.ymin,
                    xmax: core.bounds.xmax,
                    ymax: core.bounds.ymax,
                },
            }
        })
    }

    /// triangle_mesh_quality (triangle_api.c:102): the failure-free
    /// wrapper of quality_statistics. Wired to the landed 1:1
    /// transliteration (the exact-predicate counters advance exactly
    /// like the C call's side effects).
    pub fn quality(&self) -> Result<Quality, Error> {
        Self::with_core_mut(self, |behavior, mut core| {
            let mut q = Quality::default();
            crate::algorithm::quality::quality_statistics(&mut core, behavior, &mut q);
            Ok(q)
        })
    }

    /// triangle_check_mesh (triangle_api.c:163): the failure count of
    /// checkmesh (C semantics: a count, not an error). Wired to the
    /// landed 1:1 transliteration; the noexact save/restore runs
    /// exactly like C's inside the call.
    pub fn check_mesh(&self) -> usize {
        Self::with_parts_mut(self, |behavior, mut core| {
            crate::algorithm::quality::check_mesh(&mut core, behavior) as usize
        })
    }

    /// triangle_check_delaunay (triangle_api.c:172): the failure count
    /// of checkdelaunay. Wired to the landed 1:1 transliteration.
    pub fn check_delaunay(&self) -> usize {
        Self::with_parts_mut(self, |behavior, mut core| {
            crate::algorithm::quality::check_delaunay(&mut core, behavior) as usize
        })
    }

    /// triangle_memory (triangle_api.c:143): the mirror of C's
    /// maxitems * itembytes sum over the eight pools. Landed for real:
    /// WordPool high_water is the C maxitems mirror and stride * 8 is
    /// itembytes (ADR 0003), so the sum runs over the landed pools.
    pub fn memory_bytes(&self) -> usize {
        fn pool_bytes(p: &WordPool) -> usize {
            p.high_water() as usize * p.stride() as usize * 8
        }
        Self::with_parts(self, |_behavior, core| {
            pool_bytes(&core.vertices)
                + pool_bytes(&core.triangles)
                + pool_bytes(&core.subsegs)
                + pool_bytes(&core.viri)
                + core.badsubsegs.pool_bytes()
                + core.badtriangles.pool_bytes()
                + pool_bytes(&core.flipstackers)
                + pool_bytes(&core.splaynodes)
        })
    }
}

// The read wrappers of triangle_api.c (493-555): C opens the file
// ("r"), runs the reader, closes it, and answers TRI_FILE_OPEN when
// fopen returned NULL. The port's read surface is two-layered since
// the reader sink rung (ADR 0008): the public sink forms (the
// read_*_from twins below) take the already open stream - the
// read-side twin of the write side's six writer sinks, so in-memory
// bytes (Cursor, sockets, pipes) feed the readers exactly like the
// writers - and run one call into the intake seam (io/intake.rs,
// issue #78), the one deep module behind the four readers, owning
// the parse-plus-convert work and the triangle-io error mapping,
// the neutral triangle-io types invisible at its interface. The
// filename forms are thin adapters over the sink forms: File::open
// (its error wraps into Error::Io, carrying the real io::Error,
// richer than C's bare code; D31's equivalence class) plus one
// delegation - no parse logic lives in the adapters. TRI_FILE_READ
// (a fgets NULL) surfaces as Error::Io with the same io::Error
// payload and the raw -1 TODO failures as Error::Input with the
// funnel arm's exact TRI_FAILURE payload (the issue #70 mapping,
// owned by intake.rs); the public error surface is unchanged.

/// triangle_read_nodes (triangle_api.c:493-508). The filename form:
/// the thin adapter over the sink form below (ADR 0008) - the open
/// (C's fopen, TRI_FILE_OPEN on NULL) is its only own responsibility,
/// everything after is the sink form's delegation into the intake
/// seam.
pub fn read_nodes(
    nodefilename: &str,
    io: &mut MeshInput,
    firstnode: &mut i32,
) -> Result<(), Error> {
    let mut file = std::fs::File::open(nodefilename).map_err(Error::Io)?;
    read_nodes_from(&mut file, io, firstnode)
}

/// The sink form of triangle_read_nodes (triangle_api.c:493-508):
/// the C function opens the file and answers TRI_FILE_OPEN when
/// fopen returned NULL; this form receives the already open stream -
/// the read-side twin of the write side's writer sinks - and runs
/// the identical parse-and-convert through the intake seam
/// (io/intake.rs). The asserted values are pinned by construction,
/// never via the C oracle; the example is feature-independent (no
/// acute-gated calls), so both feature settings run it.
///
/// ```
/// use triangle::MeshInput;
///
/// let src = b"3 2 0 0\n0 0.0 0.0\n1 1.0 0.0\n2 0.0 1.0\n";
/// let mut input = MeshInput::default();
/// let mut firstnode = -1;
/// triangle::api::read_nodes_from(
///     &mut std::io::Cursor::new(src),
///     &mut input,
///     &mut firstnode,
/// )
/// .expect("read_nodes_from");
/// assert_eq!(input.points.len(), 3);
/// assert_eq!(input.points[2].x, 0.0);
/// assert_eq!(input.points[2].y, 1.0);
/// assert_eq!(input.attributes_per_point, 0);
/// assert_eq!(firstnode, 0);
/// ```
pub fn read_nodes_from(
    r: &mut dyn std::io::Read,
    io: &mut MeshInput,
    firstnode: &mut i32,
) -> Result<(), Error> {
    crate::io::intake::read_nodes(r, io, firstnode)
}

/// triangle_read_poly (triangle_api.c:509-523). The filename form:
/// the thin adapter over the sink form below (ADR 0008).
pub fn read_poly(polyfilename: &str, io: &mut MeshInput, firstnode: &mut i32) -> Result<(), Error> {
    let mut file = std::fs::File::open(polyfilename).map_err(Error::Io)?;
    read_poly_from(&mut file, io, firstnode)
}

/// The sink form of triangle_read_poly (triangle_api.c:509-523):
/// the C function opens the file; this form receives the already
/// open stream - the read-side twin of the write side's writer
/// sinks - and runs the identical parse-and-convert through the
/// intake seam (io/intake.rs). The asserted values are pinned by
/// construction, never via the C oracle; the example is
/// feature-independent (no acute-gated calls), so both feature
/// settings run it.
///
/// ```
/// use triangle::MeshInput;
///
/// let src = b"3 2 0 0\n1 0.0 0.0\n2 1.0 0.0\n3 0.0 1.0\n3 0\n1 1 2\n2 2 3\n3 3 1\n1\n1 0.5 0.5\n0\n";
/// let mut input = MeshInput::default();
/// let mut firstnode = -1;
/// triangle::api::read_poly_from(&mut std::io::Cursor::new(src), &mut input, &mut firstnode)
///     .expect("read_poly_from");
/// assert_eq!(input.points.len(), 3);
/// assert_eq!(input.segments, vec![[1, 2], [2, 3], [3, 1]]);
/// // the zero marker flag reads no markers, so the list stays empty
/// assert!(input.segment_markers.is_empty());
/// assert_eq!(input.holes.len(), 1);
/// assert_eq!(input.holes[0].x, 0.5);
/// assert_eq!(input.holes[0].y, 0.5);
/// assert_eq!(firstnode, 1);
/// ```
pub fn read_poly_from(
    r: &mut dyn std::io::Read,
    io: &mut MeshInput,
    firstnode: &mut i32,
) -> Result<(), Error> {
    crate::io::intake::read_poly(r, io, firstnode)
}

/// triangle_read_elements (triangle_api.c:525-539). The filename
/// form: the thin adapter over the sink form below (ADR 0008).
pub fn read_elements(elefilename: &str, io: &mut MeshInput) -> Result<(), Error> {
    let mut file = std::fs::File::open(elefilename).map_err(Error::Io)?;
    read_elements_from(&mut file, io)
}

/// The sink form of triangle_read_elements (triangle_api.c:525-539):
/// the C function opens the file; this form receives the already
/// open stream - the read-side twin of the write side's writer
/// sinks - and runs the identical parse-and-convert through the
/// intake seam (io/intake.rs). The asserted values are pinned by
/// construction, never via the C oracle; the example is
/// feature-independent (no acute-gated calls), so both feature
/// settings run it.
///
/// ```
/// use triangle::MeshInput;
///
/// let src = b"2 3 0\n1 0 1 2\n2 1 2 3\n";
/// let mut input = MeshInput::default();
/// triangle::api::read_elements_from(&mut std::io::Cursor::new(src), &mut input)
///     .expect("read_elements_from");
/// assert_eq!(input.corners_per_element, 3);
/// assert_eq!(input.elements, vec![0, 1, 2, 1, 2, 3]);
/// assert_eq!(input.attributes_per_element, 0);
/// ```
pub fn read_elements_from(r: &mut dyn std::io::Read, io: &mut MeshInput) -> Result<(), Error> {
    crate::io::intake::read_elements(r, io)
}

/// triangle_read_area (triangle_api.c:541-555). The filename form:
/// the thin adapter over the sink form below (ADR 0008).
pub fn read_area(areafilename: &str, io: &mut MeshInput) -> Result<(), Error> {
    let mut file = std::fs::File::open(areafilename).map_err(Error::Io)?;
    read_area_from(&mut file, io)
}

/// The sink form of triangle_read_area (triangle_api.c:541-555): the
/// C function opens the file; this form receives the already open
/// stream - the read-side twin of the write side's writer sinks -
/// and runs the identical parse-and-convert through the intake seam
/// (io/intake.rs). Like C, which reads io->numberoftriangles that
/// the .ele read set, the .ele fill has to precede the .area read.
/// The asserted values are pinned by construction, never via the C
/// oracle; the example is feature-independent (no acute-gated
/// calls), so both feature settings run it.
///
/// ```
/// use triangle::MeshInput;
///
/// let elements = b"2 3 0\n1 0 1 2\n2 1 2 3\n";
/// let areas = b"2\n1 0.25\n2\n";
/// let mut input = MeshInput::default();
/// triangle::api::read_elements_from(&mut std::io::Cursor::new(elements), &mut input)
///     .expect("read_elements_from");
/// triangle::api::read_area_from(&mut std::io::Cursor::new(areas), &mut input)
///     .expect("read_area_from");
/// assert_eq!(input.triangle_areas, vec![0.25, -1.0]);
/// ```
pub fn read_area_from(r: &mut dyn std::io::Read, io: &mut MeshInput) -> Result<(), Error> {
    crate::io::intake::read_area(r, io)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::input::{Hole, Region};
    use crate::options::Behavior;
    use std::io::Cursor;

    fn empty_input() -> MeshInput {
        MeshInput::default()
    }

    fn triangle_input() -> MeshInput {
        MeshInput {
            points: vec![
                Point2 { x: 0.0, y: 0.0 },
                Point2 { x: 1.0, y: 0.0 },
                Point2 { x: 0.0, y: 1.0 },
            ],
            ..MeshInput::default()
        }
    }

    fn scaffold(behavior: Behavior, input: &MeshInput) -> Mesh {
        Mesh::construct(behavior, input, 0).expect("pool geometry")
    }

    #[test]
    fn triangulate_runs_the_create_sequence() {
        // triangle_api.c:200-256 end to end: the three vertices reach
        // the pool through transfernodes, delaunay triangulates them
        // (one triangle, hullsize 3), the -p/-q gates stay closed,
        // and the m->edges writer computes (3 * 1 + 3) / 2 = 3
        // (triangle_api.c:252-253). The output half runs the
        // triangle_mesh_copy lift over the created mesh.
        let mesh =
            triangulate(Options::new(), &triangle_input()).expect("triangulate must succeed");
        let s = mesh.statistics();
        assert_eq!(s.vertices, 3);
        assert_eq!(s.triangles, 1);
        assert_eq!(s.hullsize, 3);
        assert_eq!(s.edges, 3);
        assert_eq!(s.subsegs, 0);
        assert_eq!(
            s.bounds,
            BoundingBox {
                xmin: 0.0,
                ymin: 0.0,
                xmax: 1.0,
                ymax: 1.0
            }
        );
        assert_eq!(mesh.check_mesh(), 0);
        assert_eq!(mesh.check_delaunay(), 0);
        // The output lift (triangle_api.c:362-428): the vertices
        // marshal in traversal order (input order here), the single
        // element records its corners, and a second run returns the
        // same lists - the pointmarker restore (triangle_api.c:
        // 423-425) put the original markers back over the numbers,
        // so the walk is idempotent.
        let out = mesh.output(false, false).expect("output");
        assert_eq!(out.points, triangle_input().points);
        // Without -p the hull marking of the create sequence left 1
        // on every convex-hull vertex (removeghosts, triangle.c:
        // 4522-4523, and divconqdelaunay, 4722-4723); writenodes
        // marshals those marks.
        assert_eq!(out.point_markers, vec![1, 1, 1]);
        assert_eq!(out.attributes_per_point, 0);
        assert!(out.point_attributes.is_empty());
        assert_eq!(out.corners, 3);
        assert_eq!(out.elements.len(), 3);
        let mut corners = out.elements.clone();
        corners.sort();
        assert_eq!(corners, vec![1, 2, 3]);
        // the element is the positively oriented (area 0.5)
        // triangle over the three numbered vertices
        let tri: Vec<Point2> = out
            .elements
            .iter()
            .map(|&corner| out.points[(corner - 1) as usize])
            .collect();
        let area = 0.5
            * ((tri[1].x - tri[0].x) * (tri[2].y - tri[0].y)
                - (tri[2].x - tri[0].x) * (tri[1].y - tri[0].y));
        assert!((area - 0.5).abs() < 1e-12);
        assert_eq!(out.attributes_per_element, 0);
        assert!(out.element_attributes.is_empty());
        assert!(out.segments.is_empty());
        assert!(out.segment_markers.is_empty());
        assert_eq!(out.number_of_holes, 0);
        assert_eq!(out.number_of_regions, 0);
        assert!(out.edges.is_empty());
        assert!(out.edge_markers.is_empty());
        assert!(out.neighbors.is_empty());
        assert_eq!(mesh.output(false, false).expect("second output"), out);
    }

    #[test]
    fn triangulate_funnels_the_transfer_nodes_input_error() {
        // C's transfernodes returns TRI_INPUT below three points
        // (triangle.c:7710-7712); triangle_mesh_create funnels the
        // status (triangle_api.c:204-206) and the port carries the
        // same code as Error::Input exactly there.
        let mut input = triangle_input();
        input.points.pop();
        let err = triangulate(Options::new(), &input)
            .err()
            .expect("two points must fail");
        assert!(matches!(err, Error::Input(_)));
    }

    #[test]
    fn triangulate_rejects_a_bad_fixed_area() {
        let mut opts = Options::new();
        opts.fixed_area(0.0);
        let err = triangulate(opts, &empty_input())
            .err()
            .expect("must fail on a bad fixed area");
        assert!(matches!(err, Error::Options(_)));
    }

    #[test]
    fn load_mesh_validates_input() {
        // The shell's input validation (the triangle_check_triangleio
        // mirror) funnels Error::Input exactly like triangulate's.
        let mut input = triangle_input();
        input.segments = vec![[0, 3]];
        let err = Mesh::load_mesh(Options::new(), &input)
            .err()
            .expect("load_mesh must fail on bad input");
        assert!(matches!(err, Error::Input(_)));
    }

    #[test]
    fn load_mesh_funnels_the_reconstruct_input_error() {
        // C's reconstruct returns TRI_INPUT riding the value channel
        // below three corners (triangle.c:5520-5522);
        // triangle_mesh_load stores the result in m->hullsize and
        // returns the raw code on the negative (triangle_api.c:
        // 301-303); the port funnels the same status exactly there
        // (D8). A malformed element list (corners below 3) is the
        // failure shape.
        let mut input = triangle_input();
        input.corners_per_element = 2;
        input.elements = vec![1, 2];
        let err = Mesh::load_mesh(Options::new(), &input)
            .err()
            .expect("a malformed element list must fail");
        assert!(matches!(err, Error::Input(_)));
    }

    /// The -r lift helper: a MeshOutput marshalled by Mesh::output
    /// (the triangle_mesh_copy lift) re-read as the MeshInput the
    /// reconstruct path consumes (the C -r flow: read .node, .ele and
    /// .poly back in).
    fn lift_input(out: &MeshOutput) -> MeshInput {
        MeshInput {
            points: out.points.clone(),
            point_markers: out.point_markers.clone(),
            elements: out.elements.clone(),
            corners_per_element: out.corners,
            segments: out.segments.clone(),
            segment_markers: out.segment_markers.clone(),
            ..MeshInput::default()
        }
    }

    fn square_pslg_input() -> MeshInput {
        MeshInput {
            points: vec![
                Point2 { x: 0.0, y: 0.0 },
                Point2 { x: 1.0, y: 0.0 },
                Point2 { x: 1.0, y: 1.0 },
                Point2 { x: 0.0, y: 1.0 },
            ],
            segments: vec![[1, 2], [2, 3], [3, 4], [4, 1]],
            ..MeshInput::default()
        }
    }

    #[test]
    fn load_mesh_reconstructs_a_lifted_pslg_mesh() {
        // triangle_api.c:285-330 over a lifted square PSLG: the base
        // mesh triangulates through the surface, Mesh::output
        // marshals it, and load_mesh reconstructs the same mesh from
        // the marshalled lists. Pinned by construction: the vertex,
        // element and segment counts (4 / 2 / 4 subsegs), hullsize
        // (the square's four boundary edges), the edges writer
        // ((3 * 2 + 4) / 2 = 5), checksegments under -r (usesegments
        // derives refine; no formskeleton call - reconstruct carries
        // the segments), the same triangle set as the base, and the
        // neighbor connectivity through traversal.
        let mut opts = Options::new();
        opts.pslg().neighbors();
        let base = triangulate(opts, &square_pslg_input()).expect("pslg create");
        let out = base.output(true, true).expect("output");
        assert_eq!(out.corners, 3);
        assert_eq!(out.elements.len(), 6);
        assert_eq!(out.segments.len(), 4);
        let mut load_opts = Options::new();
        load_opts.refine().neighbors();
        let loaded = Mesh::load_mesh(load_opts, &lift_input(&out)).expect("load");
        let s = loaded.statistics();
        assert_eq!(s.vertices, 4);
        assert_eq!(s.triangles, 2);
        assert_eq!(s.subsegs, 4);
        assert_eq!(s.hullsize, 4);
        assert_eq!(s.edges, 5);
        {
            let core = loaded.core.borrow();
            assert!(core.phase.checksegments);
            assert_eq!(core.input.holes, 0);
            assert_eq!(core.input.regions, 0);
        }
        // The reconstructed triangle set is the base's: reconstruct
        // reads the .ele list, so the relifted corner triples match
        // the marshalled ones exactly.
        let relifted = loaded.output(false, false).expect("output");
        let mut triples: Vec<[i32; 3]> = relifted
            .elements
            .chunks(3)
            .map(|c| [c[0], c[1], c[2]])
            .collect();
        triples.sort();
        let mut base_triples: Vec<[i32; 3]> =
            out.elements.chunks(3).map(|c| [c[0], c[1], c[2]]).collect();
        base_triples.sort();
        assert_eq!(triples, base_triples);
        // Neighbor connectivity through traversal (writeneighbors):
        // -1 faces outer space on exactly the hullsize sides, and the
        // two triangles name each other across the diagonal.
        let out2 = loaded.output(false, true).expect("neighbors output");
        assert_eq!(out2.neighbors.len(), 6);
        let mut hull_sides = 0;
        let mut interior: Vec<(i32, i32)> = Vec::new();
        for (i, chunk) in out2.neighbors.chunks(3).enumerate() {
            for &n in chunk {
                if n < 0 {
                    hull_sides += 1;
                } else {
                    interior.push((i as i32 + 1, n));
                }
            }
        }
        assert_eq!(hull_sides, 4);
        interior.sort();
        assert_eq!(interior, vec![(1, 2), (2, 1)]);
        // The loaded mesh is topologically consistent and (constraint)
        // Delaunay exactly like the base.
        assert_eq!(loaded.check_mesh(), 0);
        assert_eq!(loaded.check_delaunay(), 0);
    }

    #[test]
    fn load_mesh_stores_the_input_hole_and_region_counters() {
        // The poly gate's stores (triangle_api.c:315-317) with
        // triangles in the reconstructed mesh: the counts of the
        // input lists survive for the writers (load does not consume
        // the lists - no carveholes here - it only counts them).
        let mut opts = Options::new();
        opts.pslg().refine();
        let base = triangulate(Options::new(), &square_pslg_input()).expect("create");
        let out = base.output(false, false).expect("output");
        let mut input = lift_input(&out);
        input.holes = vec![Hole { x: 0.5, y: 0.5 }];
        input.regions = vec![Region {
            x: 0.25,
            y: 0.25,
            attribute: 5.0,
            max_area: 0.0,
        }];
        let loaded = Mesh::load_mesh(opts, &input).expect("pr load");
        {
            let core = loaded.core.borrow();
            assert_eq!(core.input.holes, 1);
            assert_eq!(core.input.regions, 1);
        }
    }

    #[test]
    fn load_mesh_zeroes_holes_and_regions_without_poly() {
        // The else arm (triangle_api.c:318-324): without -p the
        // non-empty input lists still zero the counters (no PSLG, no
        // holes or regional attributes; the owned input makes C's
        // accidental-free() concern moot, the zero stores stay
        // verbatim).
        let mut opts = Options::new();
        opts.refine();
        let base = triangulate(Options::new(), &square_pslg_input()).expect("create");
        let out = base.output(false, false).expect("output");
        let mut input = lift_input(&out);
        assert!(input.segments.is_empty());
        input.holes = vec![Hole { x: 0.5, y: 0.5 }];
        input.regions = vec![Region {
            x: 0.25,
            y: 0.25,
            attribute: 5.0,
            max_area: 0.0,
        }];
        let loaded = Mesh::load_mesh(opts, &input).expect("r load");
        {
            let core = loaded.core.borrow();
            assert_eq!(core.input.holes, 0);
            assert_eq!(core.input.regions, 0);
        }
    }

    #[test]
    fn load_then_refine_enlarges_a_quality_mesh() {
        // The -r flow end to end (main.c:44-52): a skinny base mesh
        // loaded through the surface, then Mesh::refine under -q20
        // with a Steiner budget; the refined mesh is enlarged, valid
        // (check_mesh passes) and count-consistent with the edges
        // writer formula (3 * triangles + hullsize) / 2
        // (triangle_api.c:326-327 at load, 354-355 refreshed at
        // refine).
        let skinny = MeshInput {
            points: vec![
                Point2 { x: 0.0, y: 0.0 },
                Point2 { x: 2.0, y: 0.0 },
                Point2 { x: 1.0, y: 0.1 },
            ],
            ..MeshInput::default()
        };
        let base = triangulate(Options::new(), &skinny).expect("plain create");
        let out = base.output(false, false).expect("output");
        let mut load_opts = Options::new();
        load_opts
            .refine()
            .quality()
            .min_angle(20.0)
            .steiner_limit(50);
        let mut loaded = Mesh::load_mesh(load_opts, &lift_input(&out)).expect("load");
        let before = loaded.statistics();
        assert_eq!(before.triangles, 1);
        assert_eq!(before.hullsize, 3);
        assert_eq!(before.edges, (3 * before.triangles + before.hullsize) / 2);
        loaded.refine().expect("refine");
        let after = loaded.statistics();
        assert!(after.triangles > before.triangles);
        assert_eq!(after.edges, (3 * after.triangles + after.hullsize) / 2);
        assert_eq!(loaded.check_mesh(), 0);
    }

    /// Hand-insert one triangle into a scaffolded mesh (the landed core
    /// primitives; the input points stay unloaded pending transfernodes).
    fn lone_core_triangle(m: &mut Mesh, pa: (f64, f64), pb: (f64, f64), pc: (f64, f64)) {
        let core = &mut *m.core.borrow_mut();
        let a = core.vx_alloc().expect("vertex");
        core.set_vx_x(a, pa.0);
        core.set_vx_y(a, pa.1);
        let e = core.vx_alloc().expect("vertex");
        core.set_vx_x(e, pb.0);
        core.set_vx_y(e, pb.1);
        let c = core.vx_alloc().expect("vertex");
        core.set_vx_x(c, pc.0);
        core.set_vx_y(c, pc.1);
        let t = core.make_triangle(false, false).expect("tri");
        core.set_org(t, a);
        core.set_dest(t, e);
        core.set_apex(t, c);
    }

    #[test]
    fn refine_gates_on_quality_and_keeps_edges_at_zero() {
        // triangle_api.c:347: without -q the stage is a no-op even with
        // triangles in the mesh, and the m->edges writer
        // (triangle_api.c:354-355) lives inside the gate, so the
        // statistics field stays 0; the output lift runs over the
        // untouched mesh.
        let b = Options::new().validate().expect("validate");
        let mut m = scaffold(b, &empty_input());
        lone_core_triangle(&mut m, (0.0, 0.0), (2.0, 0.0), (1.0, 1.0));
        assert!(m.refine().is_ok());
        assert_eq!(m.statistics().edges, 0);
        // The output lift over the hand-inserted triangle: the
        // corners are the numbered vertices, the marker list the
        // default zeros.
        let out = m.output(false, false).expect("output");
        assert_eq!(out.points.len(), 3);
        assert_eq!(out.point_markers, vec![0, 0, 0]);
        assert_eq!(out.elements.len(), 3);
        let mut corners = out.elements.clone();
        corners.sort();
        assert_eq!(corners, vec![1, 2, 3]);
    }

    #[test]
    fn refine_runs_the_quality_stage_through_the_surface() {
        // A 45-45-90 triangle under -q20 has no bad triangle (45 > 20),
        // so the stage drains an empty queue: Ok, the mesh keeps its
        // single triangle, and the edges writer computes
        // (3 * 1 + 0) / 2 = 1 (triangle_api.c:354-355).
        let mut opts = Options::new();
        opts.quality();
        opts.min_angle(20.0);
        let b = opts.validate().expect("validate");
        let mut m = scaffold(b, &empty_input());
        lone_core_triangle(&mut m, (0.0, 0.0), (2.0, 0.0), (1.0, 1.0));
        assert!(m.refine().is_ok());
        assert_eq!(m.statistics().triangles, 1);
        assert_eq!(m.statistics().edges, 1);
        // The output lift over the refined mesh: one element, its
        // corners the numbered vertices.
        let out = m.output(false, false).expect("output");
        assert_eq!(out.elements, vec![1, 2, 3]);
        assert_eq!(out.point_markers, vec![0, 0, 0]);
    }

    #[test]
    #[cfg(feature = "acute")]
    fn refine_repairs_a_skinny_triangle_through_the_acute_path() {
        // The acute build's twin of the NO_ACUTE test below: the same
        // skinny triangle drains its bad-triangle queue through the
        // Ruppert loop, every split through findNewSPLocation
        // (triangle.c:7437, live since stage-1 acute C #43), under a
        // Steiner budget; the mesh grows past the initial triangle.
        let mut opts = Options::new();
        opts.quality();
        opts.min_angle(20.0);
        opts.steiner_limit(50);
        let b = opts.validate().expect("validate");
        let mut m = scaffold(b, &empty_input());
        lone_core_triangle(&mut m, (0.0, 0.0), (2.0, 0.0), (1.0, 0.1));
        assert!(m.refine().is_ok());
        assert!(m.statistics().triangles > 1);
    }

    #[test]
    #[cfg(not(feature = "acute"))]
    fn refine_repairs_a_skinny_triangle_through_the_surface() {
        // The NO_ACUTE compile shape: the same skinny triangle drains
        // its bad-triangle queue through the Ruppert loop under a
        // Steiner budget; the mesh grows past the initial triangle.
        let mut opts = Options::new();
        opts.quality();
        opts.min_angle(20.0);
        opts.steiner_limit(50);
        let b = opts.validate().expect("validate");
        let mut m = scaffold(b, &empty_input());
        lone_core_triangle(&mut m, (0.0, 0.0), (2.0, 0.0), (1.0, 0.1));
        assert!(m.refine().is_ok());
        assert!(m.statistics().triangles > 1);
    }

    #[test]
    fn quality_and_checks_wired_through_the_surface() {
        // The frozen &self signatures run the landed transliterations
        // through the RefCell bridge: an empty construction mesh has no
        // triangle to check (zero horrors), and quality_statistics
        // reports its all-empty initial shape.
        let b = Options::new().validate().expect("validate");
        let m = scaffold(b, &empty_input());
        assert_eq!(m.check_mesh(), 0);
        assert_eq!(m.check_delaunay(), 0);
        let q = m.quality().expect("quality never fails in C");
        assert_eq!(q.angle_table, [0usize; 18]);
        assert_eq!(q.aspect_table, [0usize; 16]);
        // an empty (never-run) mesh keeps C's degenerate extrema: the
        // zero bounds square to minaltitude 0, so shortest collapses
        // onto it and biggest_angle stays at its 180.0 init.
        assert_eq!(q.shortest, 0.0);
        assert_eq!(q.longest, 0.0);
        assert_eq!(q.biggest_angle, 180.0);
    }

    #[test]
    fn check_mesh_reports_a_hand_broken_mesh_through_the_surface() {
        // A deliberately inverted triangle inside the core: the
        // hand-broken construction reports one horror (the inversion
        // probe; every edge is a hull edge, so nothing else fires).
        let b = Options::new().validate().expect("validate");
        let m = scaffold(b, &empty_input());
        {
            let core = &mut *m.core.borrow_mut();
            let v_a = core.vx_alloc().expect("vx");
            core.set_vx_x(v_a, 0.0);
            core.set_vx_y(v_a, 0.0);
            let v_b = core.vx_alloc().expect("vx");
            core.set_vx_x(v_b, 1.0);
            core.set_vx_y(v_b, 0.0);
            let v_c = core.vx_alloc().expect("vx");
            core.set_vx_x(v_c, 0.0);
            core.set_vx_y(v_c, -1.0);
            let t = core.make_triangle(false, false).expect("tri");
            core.set_org(t, v_a);
            core.set_dest(t, v_b);
            core.set_apex(t, v_c);
        }
        // the opaque counters surface: statistics reports the vertices
        // and the triangle now (edges stays 0 until refine runs its
        // writer; this mesh never calls refine).
        let s = m.statistics();
        assert_eq!(s.vertices, 3);
        assert_eq!(s.triangles, 1);
        assert_eq!(s.edges, 0);
        assert_eq!(m.check_mesh(), 1);
        // the mesh is otherwise empty-Delaunay: no adjacent pair exists
        assert_eq!(m.check_delaunay(), 0);
    }

    #[test]
    fn counters_are_the_frozen_zeroed_shape() {
        let b = Options::new().validate().expect("validate");
        let m = scaffold(b, &empty_input());
        assert_eq!(m.statistics(), Statistics::default());
        assert_eq!(m.check_mesh(), 0);
        assert_eq!(m.check_delaunay(), 0);
        // Fresh pools: no id ever handed out, so C's maxitems-term sum
        // is zero exactly like a poolzero'd C mesh.
        assert_eq!(m.memory_bytes(), 0);
    }

    #[test]
    fn memory_bytes_counts_the_pools_maxitems() {
        // -p with -a (area constraints in the row) and a couple of
        // allocated triangles: the C sum counts the rows ever handed
        // out (maxitems), so allocating grows it.
        let mut opts = Options::new();
        opts.pslg().variable_area();
        let b = opts.validate().expect("validate");
        let m = scaffold(b, &empty_input());
        assert_eq!(m.memory_bytes(), 0);
        let (first, second, rows) = {
            let core = &mut *m.core.borrow_mut();
            let first = core.make_triangle(true, true).expect("alloc");
            let second = core.make_triangle(true, true).expect("alloc");
            let rows = core.tri_shape.stride;
            (first, second, rows)
        };
        assert!(m.memory_bytes() > 0);
        assert!(rows >= 10);
        assert_eq!(m.memory_bytes(), 2 * rows * 8);
        let _ = (first, second);
    }

    #[test]
    fn triangulate_runs_the_pslg_segment_gate() {
        // -p opens the usesegments gate (triangle_api.c:217-226):
        // checksegments flips, formskeleton inserts the three PSLG
        // segments as subsegments, and the poly gate (228-233) stores
        // the hole/region counters (both zero with empty lists).
        let mut opts = Options::new();
        opts.pslg();
        let mut input = triangle_input();
        input.segments = vec![[1, 2], [2, 3], [3, 1]];
        input.segment_markers = vec![7, 8, 9];
        let mesh = triangulate(opts, &input).expect("pslg create");
        let s = mesh.statistics();
        assert_eq!(s.vertices, 3);
        assert_eq!(s.triangles, 1);
        assert_eq!(s.subsegs, 3);
        {
            let core = mesh.core.borrow();
            assert!(core.phase.checksegments);
            assert_eq!(core.input.holes, 0);
            assert_eq!(core.input.regions, 0);
        }
    }

    #[test]
    fn triangulate_stores_the_hole_and_region_counters() {
        // The poly gate's stores (triangle_api.c:229-230) with
        // non-empty lists: a square PSLG with one hole seed and one
        // region entry; carveholes consumes both lists and the
        // counters stay stored.
        let mut opts = Options::new();
        opts.pslg();
        let input = MeshInput {
            points: vec![
                Point2 { x: 0.0, y: 0.0 },
                Point2 { x: 1.0, y: 0.0 },
                Point2 { x: 1.0, y: 1.0 },
                Point2 { x: 0.0, y: 1.0 },
            ],
            segments: vec![[1, 2], [2, 3], [3, 4], [4, 1]],
            holes: vec![Hole { x: 0.5, y: 0.5 }],
            regions: vec![Region {
                x: 0.25,
                y: 0.25,
                attribute: 5.0,
                max_area: 0.0,
            }],
            ..MeshInput::default()
        };
        let mesh = triangulate(opts, &input).expect("holed square create");
        {
            let core = mesh.core.borrow();
            assert_eq!(core.input.holes, 1);
            assert_eq!(core.input.regions, 1);
        }
    }

    #[test]
    fn triangulate_runs_the_quality_gate() {
        // A skinny input triangle under -q20 with a Steiner budget:
        // the quality gate (triangle_api.c:242-250) runs
        // enforcequality over the loaded vertices, the mesh grows
        // past the initial triangle, and the edges writer counts the
        // grown mesh.
        let mut opts = Options::new();
        opts.quality();
        opts.min_angle(20.0);
        opts.steiner_limit(50);
        let input = MeshInput {
            points: vec![
                Point2 { x: 0.0, y: 0.0 },
                Point2 { x: 2.0, y: 0.0 },
                Point2 { x: 1.0, y: 0.1 },
            ],
            ..MeshInput::default()
        };
        let mesh = triangulate(opts, &input).expect("quality create");
        let s = mesh.statistics();
        assert!(s.triangles > 1);
        assert_eq!(s.edges, (3 * s.triangles + s.hullsize) / 2);
    }

    #[test]
    fn triangulate_promotes_to_second_order() {
        // -o2 opens the b->order > 1 gate (triangle_api.c:255-256):
        // highorder adds one node per edge of the single triangle,
        // so three input vertices become six and the triangle count
        // stays one.
        let mut opts = Options::new();
        opts.element_order(2);
        let mesh = triangulate(opts, &triangle_input()).expect("order-2 create");
        let s = mesh.statistics();
        assert_eq!(s.vertices, 6);
        assert_eq!(s.triangles, 1);
    }

    #[test]
    fn output_runs_the_poly_gate_with_segments_and_counters() {
        // triangle_api.c:400-413: -p opens the poly gate, writepoly
        // marshals the subsegments (endpoint pairs by vertex number,
        // markers in pool order) and the hole/region counters
        // surface (404-405; both zero here, and the lists are the
        // commented-out C passthrough, 407-408).
        let mut opts = Options::new();
        opts.pslg();
        let mut input = triangle_input();
        input.segments = vec![[1, 2], [2, 3], [3, 1]];
        input.segment_markers = vec![7, 8, 9];
        let mesh = triangulate(opts, &input).expect("pslg create");
        let out = mesh.output(false, false).expect("output");
        assert_eq!(out.segments.len(), 3);
        let mut pairs: Vec<[i32; 2]> = out
            .segments
            .iter()
            .map(|p| [p[0].min(p[1]), p[0].max(p[1])])
            .collect();
        pairs.sort();
        assert_eq!(pairs, vec![[1, 2], [1, 3], [2, 3]]);
        let mut markers = out.segment_markers.clone();
        markers.sort();
        assert_eq!(markers, vec![7, 8, 9]);
        assert_eq!(out.number_of_holes, 0);
        assert_eq!(out.number_of_regions, 0);
    }

    #[test]
    fn output_surfaces_the_hole_and_region_counters() {
        // The holed square through the poly gate: the m->holes /
        // m->regions stores (triangle_api.c:404-405) surface as the
        // output counts, and the square's four PSLG segments marshal
        // through writepoly.
        let mut opts = Options::new();
        opts.pslg();
        let input = MeshInput {
            points: vec![
                Point2 { x: 0.0, y: 0.0 },
                Point2 { x: 1.0, y: 0.0 },
                Point2 { x: 1.0, y: 1.0 },
                Point2 { x: 0.0, y: 1.0 },
            ],
            segments: vec![[1, 2], [2, 3], [3, 4], [4, 1]],
            holes: vec![Hole { x: 0.5, y: 0.5 }],
            regions: vec![Region {
                x: 0.25,
                y: 0.25,
                attribute: 5.0,
                max_area: 0.0,
            }],
            ..MeshInput::default()
        };
        let mesh = triangulate(opts, &input).expect("holed square create");
        let out = mesh.output(false, false).expect("output");
        assert_eq!(out.number_of_holes, 1);
        assert_eq!(out.number_of_regions, 1);
        // The hole seed sits in the unsegmented interior, so plague
        // (triangle.c:6714) erases both triangles and, with them,
        // every subsegment whose both abutting triangles are dying
        // (triangle.c:6747-6751): a square with a centered hole
        // swallows its whole PSLG, and writepoly has no subseg left
        // to marshal.
        assert!(out.segments.is_empty());
    }

    #[test]
    fn output_runs_the_edges_and_neighbors_gates() {
        // triangle_api.c:415-421: the four-point square triangulates
        // into two triangles with five edges; writeedges visits every
        // edge once (hull edges marked, the diagonal not) and
        // writeneighbors records -1 for outer space and the two
        // element numbers across the diagonal.
        let mut opts = Options::new();
        opts.neighbors();
        let input = MeshInput {
            points: vec![
                Point2 { x: 0.0, y: 0.0 },
                Point2 { x: 1.0, y: 0.0 },
                Point2 { x: 1.0, y: 1.0 },
                Point2 { x: 0.0, y: 1.0 },
            ],
            ..MeshInput::default()
        };
        let mesh = triangulate(opts, &input).expect("square create");
        let out = mesh.output(true, true).expect("output");
        assert_eq!(out.edges.len(), 5);
        let mut pairs: Vec<[i32; 2]> = out
            .edges
            .iter()
            .map(|p| [p[0].min(p[1]), p[0].max(p[1])])
            .collect();
        pairs.sort();
        // the four hull edges plus one diagonal (the cocircular
        // square leaves the diagonal choice to the triangulation)
        for hull in [[1, 2], [2, 3], [3, 4], [1, 4]] {
            assert!(pairs.contains(&hull));
        }
        assert!(pairs.contains(&[1, 3]) || pairs.contains(&[2, 4]));
        let mut markers = out.edge_markers.clone();
        markers.sort();
        assert_eq!(markers, vec![0, 1, 1, 1, 1]);
        let mut neighbors = out.neighbors.clone();
        neighbors.sort();
        assert_eq!(neighbors, vec![-1, -1, -1, -1, 1, 2]);
    }

    #[test]
    fn output_without_bounds_writes_no_markers_and_keeps_the_numbers() {
        // -B closes writenodes' marker list (triangle.c:7818-7821),
        // so the restore gate (triangle_api.c:423-425, a non-NULL
        // marker list) never fires: the marks keep the vertex
        // numbers writenodes wrote.
        let mut opts = Options::new();
        opts.no_bounds();
        let mesh = triangulate(opts, &triangle_input()).expect("create");
        let out = mesh.output(false, false).expect("output");
        assert!(out.point_markers.is_empty());
        let core = mesh.core.borrow();
        let mut t = core.vertices.traversal();
        let v1 = core.traverse_vertex(&mut t).expect("vx");
        let v2 = core.traverse_vertex(&mut t).expect("vx");
        let v3 = core.traverse_vertex(&mut t).expect("vx");
        assert_eq!(core.vx_mark(v1), 1);
        assert_eq!(core.vx_mark(v2), 2);
        assert_eq!(core.vx_mark(v3), 3);
    }

    // ------------------------------------------------------------------
    // The reader sink rung (ADR 0008): the adapter invariant - the
    // same bytes once written to a temp file and read through the
    // filename adapter, once fed through the sink form over a
    // Cursor, produce identical MeshInput state, asserted field by
    // field (MeshInput does not derive PartialEq). Pinned by
    // construction, never via the C oracle. std-only machinery: a
    // unique path under std::env::temp_dir() (process id suffix),
    // removed at the end of each test, zero new dependencies.
    // Nightly Miri runs an fs sandbox (std::fs::write is
    // unsupported under isolation), so exactly these four tests
    // carry #[cfg(not(miri))]; the sink forms doc tests stay
    // unguarded.
    // ------------------------------------------------------------------

    /// The unique temp path of one adapter-invariant test.
    fn temp_input_path(extension: &str) -> std::path::PathBuf {
        std::env::temp_dir().join(format!(
            "triangle-read-sink-{}.{extension}",
            std::process::id()
        ))
    }

    #[test]
    #[cfg(not(miri))]
    fn nodes_filename_adapter_matches_the_sink_form() {
        // The .node bytes: three vertices, one attribute, markers.
        let src = "3 2 1 1\n\
                   1 0.0 0.0 7.0 5\n\
                   2 1.0 0.0 8.0 0\n\
                   3 0.0 1.0 9.0 -3\n";
        let path = temp_input_path("node");
        std::fs::write(&path, src).expect("temp .node write");
        let mut via_file = MeshInput::default();
        let mut first_via_file = -1;
        read_nodes(
            path.to_str().expect("temp path is utf-8"),
            &mut via_file,
            &mut first_via_file,
        )
        .expect("read_nodes");
        let mut via_sink = MeshInput::default();
        let mut first_via_sink = -1;
        read_nodes_from(
            &mut Cursor::new(src.as_bytes()),
            &mut via_sink,
            &mut first_via_sink,
        )
        .expect("read_nodes_from");
        std::fs::remove_file(&path).expect("temp .node cleanup");
        assert_eq!(via_file.points, via_sink.points);
        assert_eq!(via_file.point_attributes, via_sink.point_attributes);
        assert_eq!(via_file.point_markers, via_sink.point_markers);
        assert_eq!(via_file.attributes_per_point, via_sink.attributes_per_point);
        assert_eq!(first_via_file, first_via_sink);
    }

    #[test]
    #[cfg(not(miri))]
    fn poly_filename_adapter_matches_the_sink_form() {
        // The .poly bytes: an embedded three-vertex section with
        // markers, three segments with markers, one hole, no
        // regions.
        let src = "3 2 0 1\n\
                   1 0.0 0.0 5\n\
                   2 1.0 0.0 6\n\
                   3 0.0 1.0 7\n\
                   3 1\n\
                   1 1 2 3\n\
                   2 2 3 4\n\
                   3 3 1 5\n\
                   1\n\
                   1 0.5 0.5\n\
                   0\n";
        let path = temp_input_path("poly");
        std::fs::write(&path, src).expect("temp .poly write");
        let mut via_file = MeshInput::default();
        let mut first_via_file = -1;
        read_poly(
            path.to_str().expect("temp path is utf-8"),
            &mut via_file,
            &mut first_via_file,
        )
        .expect("read_poly");
        let mut via_sink = MeshInput::default();
        let mut first_via_sink = -1;
        read_poly_from(
            &mut Cursor::new(src.as_bytes()),
            &mut via_sink,
            &mut first_via_sink,
        )
        .expect("read_poly_from");
        std::fs::remove_file(&path).expect("temp .poly cleanup");
        assert_eq!(via_file.points, via_sink.points);
        assert_eq!(via_file.point_markers, via_sink.point_markers);
        assert_eq!(via_file.segments, via_sink.segments);
        assert_eq!(via_file.segment_markers, via_sink.segment_markers);
        assert_eq!(via_file.holes, via_sink.holes);
        assert_eq!(via_file.regions, via_sink.regions);
        assert_eq!(first_via_file, first_via_sink);
    }

    #[test]
    #[cfg(not(miri))]
    fn elements_filename_adapter_matches_the_sink_form() {
        // The .ele bytes: two triangles, three corners each, one
        // attribute per element.
        let src = "2 3 1\n1 0 1 2 7.5\n2 1 2 3 -8.0\n";
        let path = temp_input_path("ele");
        std::fs::write(&path, src).expect("temp .ele write");
        let mut via_file = MeshInput::default();
        read_elements(path.to_str().expect("temp path is utf-8"), &mut via_file)
            .expect("read_elements");
        let mut via_sink = MeshInput::default();
        read_elements_from(&mut Cursor::new(src.as_bytes()), &mut via_sink)
            .expect("read_elements_from");
        std::fs::remove_file(&path).expect("temp .ele cleanup");
        assert_eq!(via_file.corners_per_element, via_sink.corners_per_element);
        assert_eq!(
            via_file.attributes_per_element,
            via_sink.attributes_per_element
        );
        assert_eq!(via_file.elements, via_sink.elements);
        assert_eq!(via_file.element_attributes, via_sink.element_attributes);
    }

    #[test]
    #[cfg(not(miri))]
    fn area_filename_adapter_matches_the_sink_form() {
        // The .area bytes read after the .ele fill (the .ele reader
        // set the element count and the corners pin, exactly where C
        // reads io->numberoftriangles): the missing second area
        // field stores -1.0 (triangle_io.c:865-867).
        let elements = "2 3 0\n1 0 1 2\n2 1 2 3\n";
        let areas = "2\n1 0.25\n2\n";
        let path = temp_input_path("area");
        std::fs::write(&path, areas).expect("temp .area write");
        let mut via_file = MeshInput::default();
        read_elements_from(&mut Cursor::new(elements.as_bytes()), &mut via_file)
            .expect("read_elements_from");
        read_area(path.to_str().expect("temp path is utf-8"), &mut via_file).expect("read_area");
        let mut via_sink = MeshInput::default();
        read_elements_from(&mut Cursor::new(elements.as_bytes()), &mut via_sink)
            .expect("read_elements_from");
        read_area_from(&mut Cursor::new(areas.as_bytes()), &mut via_sink).expect("read_area_from");
        std::fs::remove_file(&path).expect("temp .area cleanup");
        assert_eq!(via_file.elements, via_sink.elements);
        assert_eq!(via_file.corners_per_element, via_sink.corners_per_element);
        assert_eq!(via_file.triangle_areas, via_sink.triangle_areas);
        assert_eq!(via_file.triangle_areas, vec![0.25, -1.0]);
    }
}
