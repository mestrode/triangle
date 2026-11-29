// -------------------------------------------------------------------
// ACUTE MEMORY POOL (the acute.c:20 banner, the block acute.c:18-78)
// -------------------------------------------------------------------

/// C: struct acutepool (private/acute.h:6-19, the type of C's m->acute_mem,
/// triangle.h:496): the aCute scratch pool, dissolved per ADR 0002
/// section 4 item 8 into eight typed Vec<f64> buffers owned by Mesh
/// behind this feature (the `acute_mem` field, D23) with C's field
/// names and capacities. These are per-call scratch, only grown and
/// rewritten - never walked, recycled or id-addressed like the item
/// pools of ADR 0003.
///
/// Lifecycle (D23): C's acutepool_init (acute.c:22-43) allocates
/// the struct (trimalloc, acute.c:23) and its eight buffers
/// (malloc, acute.c:27-40) and hangs it off m->acute_mem inside
/// enforcequality's NO_ACUTE switch (the guarded lazy init at
/// triangle.c:7536-7540, n = 20 at triangle.c:7538); the port
/// constructs the field eagerly in Mesh::new, the site mapping
/// triangleinit's `m->acute_mem = NULL` (triangle.c:1507). The
/// empty-state shape (Option vs always-present default struct) is
/// decided as always-present: every reader sits inside the wedge
/// functions after their acutepool_resize call, so C's
/// NULL-until-enforcequality state is unobservable and the eager
/// construction is its deterministic superset. C's acutepool_resize
/// (acute.c:45-62) survives verbatim as acutepool_resize below,
/// called where C calls it (acute.c:2276, 2522). C's acutepool_deinit
/// (acute.c:64-76) and the trifree that follows it in triangledeinit
/// (triangle.c:1395-1396) dissolve into Drop of the owned field
/// (D11's RAII); triangledeinit itself is not landed yet (the mesh/mod.rs
/// module doc's NOT-landed list), so the dissolution is documented
/// there and at the mesh/mod.rs field.
#[allow(clippy::struct_field_names)] // C-parity: the C struct's field
                                     // names petalx/petaly/petalr and points_p/points_q/points_r
                                     // (private/acute.h:6-19, the mallocs at acute.c:27-40)
pub(crate) struct AcutePool {
    /// C p->size (acute.c:25): the star size the four size-dependent
    /// buffers are currently good for.
    pub(crate) size: i32,
    /// C p->initialpoly (acute.c:27, 500 REALs): the initial convex
    /// polygon the wedge functions clip down to the feasible region.
    pub(crate) initialpoly: Vec<f64>,
    /// C p->petalx, petaly, petalr (acute.c:28-30, 2n REALs each):
    /// the per-star-point petal centers and radii; the wedge functions
    /// double-buffer them, writing slot i/2 and slot numpoints + i/2
    /// per star point (acute.c:2314-2319, 2563-2568).
    pub(crate) petalx: Vec<f64>,
    pub(crate) petaly: Vec<f64>,
    pub(crate) petalr: Vec<f64>,
    /// C p->wedges (acute.c:36, 2n*20 + 40 REALs): the per-star-point
    /// wedge lines, 32 REALs per point in
    /// getWedgeIntersectionWithoutMaxAngle (stride i*16, acute.c:2347)
    /// and 40 per point in getWedgeIntersectionWithMaxAngle (stride
    /// i*20, acute.c:2598). C's own sizing comment (acute.c:32-34):
    /// "If maxangle is 0.0 we'd only need (2 * n * 16 + 36) REALs, but
    /// since we do not know if maxangle gets set later on, let's
    /// allocate enough memory right away."
    pub(crate) wedges: Vec<f64>,
    /// C p->points_p, points_q, points_r (acute.c:38-40, 500 REALs
    /// each): the three star-point scratch buffers doSmoothing hands
    /// to getStarPoints (acute.c:1877-1879).
    pub(crate) points_p: Vec<f64>,
    pub(crate) points_q: Vec<f64>,
    pub(crate) points_r: Vec<f64>,
}

impl AcutePool {
    /// C: acutepool_init (acute.c:22-43) with C's lazy-init argument
    /// n = 20 of the enforcequality call site (triangle.c:7538),
    /// dissolved into the eager construction of the Mesh field (D23;
    /// see the struct doc). The eight mallocs (acute.c:27-40) become
    /// eight zero-filled Vecs at C's exact capacities: 500 for
    /// initialpoly and the three points buffers, 2n for the three
    /// petal buffers, 2n*20 + 40 for wedges. C's malloc'd REALs are
    /// indeterminate; every slot is rewritten before its first read
    /// on every observable path, so the zero fill is unobservable
    /// (D24).
    pub(crate) fn new(n: i32) -> AcutePool {
        AcutePool {
            // C: p->size = n; (acute.c:25)
            size: n,
            // C: p->initialpoly = (REAL *)malloc(sizeof(REAL)* 500);
            // (acute.c:27)
            initialpoly: vec![0.0; 500],
            // C: p->petalx = (REAL *)malloc(sizeof(REAL)* 2 * n); and
            // the two lines below it (acute.c:28-30)
            petalx: vec![0.0; (2 * n) as usize],
            petaly: vec![0.0; (2 * n) as usize],
            petalr: vec![0.0; (2 * n) as usize],
            // The sizing comment C puts here (acute.c:32-34) is quoted
            // on the wedges field; the malloc is acute.c:36.
            wedges: vec![0.0; (2 * n * 20 + 40) as usize],
            // C: p->points_p/q/r = (REAL *)malloc(sizeof(REAL)* 500);
            // (acute.c:38-40)
            points_p: vec![0.0; 500],
            points_q: vec![0.0; 500],
            points_r: vec![0.0; 500],
        }
    }

    /// The empty placeholder of doSmoothing's scoped pool move (see
    /// doSmoothing): while the real pool is moved out of the mesh, the
    /// field holds this shape and nothing reads it (D23).
    pub(crate) fn empty() -> AcutePool {
        AcutePool {
            size: 0,
            initialpoly: Vec::new(),
            petalx: Vec::new(),
            petaly: Vec::new(),
            petalr: Vec::new(),
            wedges: Vec::new(),
            points_p: Vec::new(),
            points_q: Vec::new(),
            points_r: Vec::new(),
        }
    }

    /// The buffer pulls at the heads of the two wedge functions
    /// (`petalx = m->acute_mem->petalx; ...`, acute.c:2278-2282 and
    /// 2524-2528): the five size-dependent scratch buffers as one
    /// tuple of disjoint mutable borrows, taken once per call exactly
    /// where C takes its five local pointers. C's mesh* m parameter
    /// carries only the pool at those sites, so the mirror passes the
    /// pool itself and this method is the aliasing-free pull (D23).
    #[allow(clippy::type_complexity)] // C-parity: the tuple is C's five
                                      // local pointers, one slice per buffer (acute.c:2278-2282,
                                      // 2524-2528)
    pub(crate) fn wedge_scratch(
        &mut self,
    ) -> (&mut [f64], &mut [f64], &mut [f64], &mut [f64], &mut [f64]) {
        let AcutePool {
            petalx,
            petaly,
            petalr,
            wedges,
            initialpoly,
            ..
        } = self;
        (petalx, petaly, petalr, wedges, initialpoly)
    }
}

/// C: acutepool_resize (acute.c:45-62). Grows the four size-dependent
/// buffers when the star size n exceeds the pool's current size; the
/// 500-sized buffers (initialpoly, points_p/q/r) are size-independent
/// and stay untouched, exactly as in C. C's free/malloc pairs
/// (acute.c:50-53, 56-60) become zero-filled Vec resizes: the guard makes
/// the growth strictly increasing, and every grown slot is rewritten
/// before its first read on every observable path, so the fresh
/// garbage of C's mallocs is unobservable (D23, D24). The two C call
/// sites are the wedge functions (acute.c:2276, 2522); the mirror
/// calls this at the same statement positions.
pub(crate) fn acute_pool_resize(n: i32, p: &mut AcutePool) {
    // C: if (p->size < n) { (acute.c:46): the only-if-smaller guard.
    if p.size < n {
        // C: p->size = n; (acute.c:47)
        p.size = n;
        // Free old memory (acute.c:49-53) / Allocate new memory
        // (acute.c:55-60): the free+malloc pairs dissolve into the
        // Vec growth.
        p.petalx.resize((2 * n) as usize, 0.0);
        p.petaly.resize((2 * n) as usize, 0.0);
        p.petalr.resize((2 * n) as usize, 0.0);
        p.wedges.resize((2 * n * 20 + 40) as usize, 0.0);
    }
}

// END ACUTE MEMORY POOL (acute.c:78 banner)

// Construction-pinned unit tests: every expected value below is
// hand-derived from the C branch tables and the geometry (exact f64
// arithmetic on small, exactly representable inputs), never by running
// the C oracle.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::Mesh;
    use crate::options::Behavior;

    // -----------------------------------------------------------------
    // The stage-1 acute B tests: the acutepool capacities and resize
    // guard, the angle gates, the star walk, the wedge intersections,
    // minDistanceToNeigbor's locate paths and doSmoothing's
    // relocation, all pinned by construction (hand-derived geometry,
    // exact f64 arithmetic on exactly representable inputs), never by
    // running the C oracle. The fixtures go through the landed
    // mesh-local layer exactly like the algorithm/algorithm/refine.rs tests.
    // -----------------------------------------------------------------

    /// mesh_dim 2 like every stage-1 fixture; no extras.
    fn mesh(b: &Behavior) -> Mesh {
        Mesh::new(b, 16, 2, 0, 0).expect("mesh init")
    }

    #[test]
    fn acute_pool_init_capacities_match_c() {
        // C acutepool_init(20) (acute.c:27-40) at the enforcequality
        // call site (triangle.c:7538): 500 for initialpoly and the
        // three point buffers, 2n for the petal buffers, 2n*20+40 for
        // wedges. The Mesh field carries exactly these capacities
        // (the eager construction of D23).
        let b = Behavior::default_form();
        let m = mesh(&b);
        assert_eq!(m.acute_mem.size, 20);
        assert_eq!(m.acute_mem.initialpoly.len(), 500);
        assert_eq!(m.acute_mem.petalx.len(), 40);
        assert_eq!(m.acute_mem.petaly.len(), 40);
        assert_eq!(m.acute_mem.petalr.len(), 40);
        assert_eq!(m.acute_mem.wedges.len(), 2 * 20 * 20 + 40);
        assert_eq!(m.acute_mem.points_p.len(), 500);
        assert_eq!(m.acute_mem.points_q.len(), 500);
        assert_eq!(m.acute_mem.points_r.len(), 500);
        // and the standalone construction matches the field
        let p = AcutePool::new(20);
        assert_eq!(p.wedges.len(), m.acute_mem.wedges.len());
    }

    #[test]
    fn acute_pool_resize_only_if_smaller() {
        // C's only-if-smaller guard (acute.c:46-47): a smaller or equal
        // n is a no-op, a bigger n grows exactly the four
        // size-dependent buffers (acute.c:50-60), the 500-sized
        // buffers stay untouched.
        let mut p = AcutePool::new(20);
        acute_pool_resize(10, &mut p);
        assert_eq!(p.size, 20);
        assert_eq!(p.petalx.len(), 40);
        assert_eq!(p.wedges.len(), 2 * 20 * 20 + 40);
        acute_pool_resize(20, &mut p);
        assert_eq!(p.size, 20);
        acute_pool_resize(21, &mut p);
        assert_eq!(p.size, 21);
        assert_eq!(p.petalx.len(), 42);
        assert_eq!(p.petaly.len(), 42);
        assert_eq!(p.petalr.len(), 42);
        assert_eq!(p.wedges.len(), 2 * 21 * 20 + 40);
        assert_eq!(p.initialpoly.len(), 500);
        assert_eq!(p.points_p.len(), 500);
        assert_eq!(p.points_q.len(), 500);
        assert_eq!(p.points_r.len(), 500);
        // re-guard after growth: a smaller n is again a no-op
        acute_pool_resize(15, &mut p);
        assert_eq!(p.size, 21);
        assert_eq!(p.petalx.len(), 42);
    }
}
