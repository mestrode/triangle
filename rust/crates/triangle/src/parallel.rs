//! The parallel path's module (ADR 0005, the binding spec of the MT
//! substrate rung, issue #90; the ADR 0004 module map sketch): the
//! scoped-phase scheduler's support types live here - the claim
//! sidecar (ticket (c)), the pool shard overlay (ticket (a)) and the
//! debug-gated telemetry counters (item 10). The scheduler itself
//! (std::thread::scope, exactly T workers) and the refinement split
//! mirrors route through these types in the integration commits of
//! this same rung; the pieces land construction-tested first.
//!
//! Two rung rulings shape everything here (disclosed on issue #90):
//! the parallel-path bodies are mirrors, not shared calls - the
//! serial zone keeps its `&mut Mesh` transliterations untouched, and
//! the parallel split machinery operates through the D35 store
//! wrapper's claimed `&self` view; and the phase-serial sandwich -
//! segment insertion, hole carving, region attributes, the -i / -F
//! constructors and the output body run serially inside a parallel
//! run (only the enforcequality work loop scales with T in this
//! rung).
//!
//! Everything in this module is safe Rust: the one unsafe pocket of
//! the port is the D35 store wrapper (mesh/pool.rs), and the claim
//! discipline enforced HERE is what makes that pocket sound. A row is
//! only read or written by the worker holding its claim; the sidecar
//! stamps are the synchronizing atomics (acquire on claim, release on
//! free), which is exactly the level Miri's MT subset validates.
//! std only: no dependencies, no libc.

// (issue #90 transitional state: the scheduler and the refinement
// mirrors land in the integration commits of this rung; until then
// only the tests exercise this module.)
#![cfg_attr(not(test), allow(dead_code))]

#[cfg(feature = "acute")] // C-parity: the aCute machinery rides
// the crate's one feature gate (ADR 0009)
use crate::acute::pool::AcutePool;
use crate::mesh::handles::NULL_ROW;
use crate::mesh::pool::{MtStore, MtViewSnapshot, Oom, WordPool};
use crate::mesh::queues::bad_tri_queue_number;
use crate::mesh::Mesh;
use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicU64, Ordering};
use std::sync::{Mutex, RwLock};

// The MT engine (the scoped-phase scheduler, the per-worker claim
// context, the work driver) and the mirrors of the transformation
// bodies (issue #90 tickets (a), (c), (d)); the mirrors are generated
// from the serial sources by this rung's mechanical transform.
#[cfg(feature = "acute")]
mod acute_mirrors;
pub(crate) mod engine;
mod mirrors;

// ---------------------------------------------------------------------
// The claim sidecar (issue #90 ticket (c), ADR 0005 section 6)
// ---------------------------------------------------------------------

/// The unclaimed stamp: no worker owns the row.
pub(crate) const CLAIM_FREE: u32 = 0;
/// The dead stamp: the row is on some shard's dead stack (or the
/// serial dead chain before the phase opened); claims must fail.
pub(crate) const CLAIM_DEAD: u32 = u32::MAX;

/// The per-row claim-flag array OUTSIDE the row words (issue #90
/// ticket (c)): row layouts stay C-identical, the claim state rides
/// beside the pool. One sidecar per pool on the parallel path.
///
/// The discipline (ADR 0005 section 6): all-or-nothing star claims
/// over the triangle rows an operation will touch, acquired in
/// ascending row-id order - the total order that keeps concurrent
/// star claims deadlock-free; a row already claimed, dead or stale
/// fails the claim, the taker releases everything it took, re-enqueues
/// the item and takes the next one. Growth (the cover) runs under the
/// sidecar's write lock, taken only at shard refills (safe points,
/// amortized off the hot path); claim CAS loops run under the read
/// lock, one lock per star claim, never per word.
pub(crate) struct ClaimSidecar {
    /// One stamp per row: CLAIM_FREE, CLAIM_DEAD or the owning
    /// worker key (1-based). Owner keys are worker id + 1, so no
    /// worker key can collide with the two special stamps.
    claims: RwLock<Vec<AtomicU32>>,
}

impl ClaimSidecar {
    /// The phase-open constructor: an empty sidecar; the scheduler
    /// covers the published frontier and stamps the serial dead
    /// chain before the workers spawn.
    pub(crate) fn new() -> ClaimSidecar {
        ClaimSidecar {
            claims: RwLock::new(Vec::new()),
        }
    }

    /// Extend the sidecar to `rows` stamped rows (never shrinks).
    /// Called at phase open and at shard refills, where the reserve
    /// under the grow mutex just advanced the published frontier -
    /// the new ids become claimable only after this cover, and the
    /// refilling worker publishes the ids to its peers only after
    /// its own alloc returns, so no claim can race the cover.
    pub(crate) fn cover(&self, rows: usize) {
        let mut claims = self.claims.write().unwrap_or_else(|e| e.into_inner());
        while claims.len() < rows {
            claims.push(AtomicU32::new(CLAIM_FREE));
        }
    }

    /// The covered row count (the test observation of the cover).
    pub(crate) fn rows_covered(&self) -> usize {
        self.claims.read().unwrap_or_else(|e| e.into_inner()).len()
    }

    /// Stamp a serially-dead row (the phase-open walk of the serial
    /// dead chain): the row must not be claimable during the phase.
    pub(crate) fn mark_serial_dead(&self, row: u32) {
        let claims = self.claims.read().unwrap_or_else(|e| e.into_inner());
        debug_assert!(row != NULL_ROW, "the null row is never dead");
        debug_assert!(
            (row as usize) < claims.len(),
            "sidecar cover must precede the serial-dead stamping"
        );
        claims[row as usize].store(CLAIM_DEAD, Ordering::Release);
    }

    /// The current owner stamp of a row (CLAIM_FREE, CLAIM_DEAD or
    /// the owner key): the wrapper's debug claim check and the test
    /// observation of the discipline.
    pub(crate) fn owner_of(&self, row: u32) -> u32 {
        let claims = self.claims.read().unwrap_or_else(|e| e.into_inner());
        debug_assert!(
            (row as usize) < claims.len(),
            "claim query beyond the sidecar cover"
        );
        claims[row as usize].load(Ordering::Acquire)
    }

    /// Try to claim one row for `owner` (Acquire on success, so the
    /// claim orders the worker's subsequent word accesses against the
    /// previous owner's release). Returns false on any non-free
    /// stamp: claimed, dead or (a bug) beyond the cover.
    pub(crate) fn try_claim(&self, row: u32, owner: u32) -> bool {
        let claims = self.claims.read().unwrap_or_else(|e| e.into_inner());
        debug_assert!(owner != CLAIM_FREE && owner != CLAIM_DEAD, "owner key");
        if (row as usize) >= claims.len() {
            return false;
        }
        claims[row as usize]
            .compare_exchange(CLAIM_FREE, owner, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
    }

    /// The all-or-nothing star claim (ADR 0005 section 6): claim the
    /// whole set or none of it. The slice is sorted (and deduplicated)
    /// in place - the ascending row-id acquisition order is the total
    /// order that keeps concurrent star claims deadlock-free - and on
    /// success the caller releases through the same (sorted) slice.
    /// On any failure the taken prefix is released here and the
    /// caller re-enqueues its item.
    pub(crate) fn try_claim_star(&self, rows: &mut Vec<u32>, owner: u32) -> bool {
        rows.sort_unstable();
        rows.dedup();
        let claims = self.claims.read().unwrap_or_else(|e| e.into_inner());
        debug_assert!(owner != CLAIM_FREE && owner != CLAIM_DEAD, "owner key");
        for (taken, &row) in rows.iter().enumerate() {
            if (row as usize) >= claims.len() {
                self.release_slice(&claims, &rows[..taken], owner);
                return false;
            }
            if claims[row as usize]
                .compare_exchange(CLAIM_FREE, owner, Ordering::AcqRel, Ordering::Acquire)
                .is_err()
            {
                self.release_slice(&claims, &rows[..taken], owner);
                return false;
            }
        }
        true
    }

    /// Release one row back to the free pool (Release, so this
    /// worker's word writes are ordered before the next owner's
    /// claim).
    pub(crate) fn release(&self, row: u32, owner: u32) {
        let claims = self.claims.read().unwrap_or_else(|e| e.into_inner());
        debug_assert_eq!(
            claims[row as usize].load(Ordering::Relaxed),
            owner,
            "release of a row the owner does not hold"
        );
        claims[row as usize].store(CLAIM_FREE, Ordering::Release);
    }

    /// Release a whole star (the abort path): the slice may be in any
    /// order; releases are independent.
    pub(crate) fn release_star(&self, rows: &[u32], owner: u32) {
        let claims = self.claims.read().unwrap_or_else(|e| e.into_inner());
        self.release_slice(&claims, rows, owner);
    }

    /// The release loop body over a held read lock.
    fn release_slice(&self, claims: &[AtomicU32], rows: &[u32], owner: u32) {
        for &row in rows {
            debug_assert!(
                (row as usize) < claims.len(),
                "release beyond the sidecar cover"
            );
            debug_assert_eq!(
                claims[row as usize].load(Ordering::Relaxed),
                owner,
                "release of a row the owner does not hold"
            );
            claims[row as usize].store(CLAIM_FREE, Ordering::Release);
        }
    }

    /// Retire a row (the dealloc path): the owner's claim becomes the
    /// dead stamp atomically, so no other worker can slip a claim
    /// into the release-retire window.
    pub(crate) fn retire(&self, row: u32, owner: u32) {
        let claims = self.claims.read().unwrap_or_else(|e| e.into_inner());
        debug_assert!((row as usize) < claims.len(), "retire beyond the cover");
        let prev = claims[row as usize].compare_exchange(
            owner,
            CLAIM_DEAD,
            Ordering::AcqRel,
            Ordering::Acquire,
        );
        debug_assert!(prev.is_ok(), "retire of a row the owner does not hold");
    }
}

// ---------------------------------------------------------------------
// The per-worker pool shard (issue #90 ticket (a), ADR 0005 section
// 4; the reuse-order relaxation is deviation D36)
// ---------------------------------------------------------------------

/// The per-worker pool shard above the unchanged WordPool (issue #90
/// ticket (a)): a reserved contiguous fresh-id block (pre-reserved
/// from the growth epoch through the store's reserve, so fresh ids
/// stay deterministic per owner) plus a per-worker dead-stack LIFO
/// chain. The exact global LIFO of the serial path is a serial-only
/// byte-identity property; on the parallel path reuse is per-shard
/// LIFO (D36), and the scoped join merges the shards into the serial
/// pool in deterministic owner order.
///
/// An allocated row always leaves `alloc` claimed for the owner: a
/// fresh row is claimed out of its unknown-to-peers block, a revived
/// dead row transitions dead -> owner atomically. A row is therefore
/// never free-and-visible to other workers between the alloc and the
/// owner's first use.
pub(crate) struct PoolShard {
    /// The owner's sidecar key (worker id + 1).
    owner: u32,
    /// Rows per fresh-block refill (the amortization knob of the
    /// grow mutex; the calibration data comes from the telemetry).
    block: usize,
    /// The reserved fresh block [fresh_base, fresh_end); the next
    /// fresh id sits at fresh_next.
    fresh_base: u32,
    fresh_next: u32,
    fresh_end: u32,
    /// The per-worker dead stack: index 0 is the oldest dead row,
    /// the top (last) is the next revive (per-shard LIFO, D36).
    dead: Vec<u32>,
    /// Live rows handed out (allocs minus deallocs): the merge's
    /// live-count delta contribution. Signed on purpose: a shard may
    /// end the phase net-negative (its worker revived more dead rows
    /// of other owners than it created).
    live: i64,
}

impl PoolShard {
    /// The spawn-time constructor: an empty shard; the first alloc
    /// refills the fresh block through the store's reserve.
    pub(crate) fn new(owner: u32, block: usize) -> PoolShard {
        debug_assert!(owner != CLAIM_FREE && owner != CLAIM_DEAD, "owner key");
        debug_assert!(block > 0, "a zero-row shard block never makes progress");
        PoolShard {
            owner,
            block,
            fresh_base: 0,
            fresh_next: 0,
            fresh_end: 0,
            dead: Vec::new(),
            live: 0,
        }
    }

    /// The shard's live-row count (the merge bookkeeping; the signed
    /// delta of the scoped-join merge).
    pub(crate) fn live_count(&self) -> i64 {
        self.live
    }

    /// Alloc one row: the shard's dead stack first (per-shard LIFO,
    /// D36), else the fresh block; a refill reserves the next
    /// contiguous block through the store (the grow mutex inside,
    /// amortized off the hot path), covers the sidecar to the
    /// refreshed frontier and refreshes the worker's store snapshot.
    /// The row leaves claimed for the owner.
    pub(crate) fn alloc(
        &mut self,
        store: &MtStore,
        snapshot: &mut MtViewSnapshot,
        stride: usize,
        sidecar: &ClaimSidecar,
    ) -> Result<u32, Oom> {
        if let Some(row) = self.dead.pop() {
            let claims_held = sidecar.retire_revive(row, self.owner);
            debug_assert!(claims_held, "revive of a row not on the dead stamp");
            self.live += 1;
            return Ok(row);
        }
        if self.fresh_next >= self.fresh_end {
            let (base, snap) = store.reserve_rows(self.block, stride)?;
            *snapshot = snap;
            sidecar.cover(snapshot.rows());
            self.fresh_base = base;
            self.fresh_next = base;
            self.fresh_end = base + self.block as u32;
        }
        let id = self.fresh_next;
        // The claim is REAL WORK, not an assertion: hoisted out of
        // the debug_assert (a debug_assert compiles out of release
        // builds, and an unstamped fresh row would be born FREE -
        // visible to peers mid-item and silently skipped by the
        // abort's created-row retire, leaking live garbage rows
        // into the merge).
        let claimed = sidecar.try_claim(id, self.owner);
        debug_assert!(claimed, "fresh block claim race");
        self.fresh_next += 1;
        self.live += 1;
        Ok(id)
    }

    /// Dealloc one row (the owner holds its claim): the claim becomes
    /// the dead stamp atomically and the row joins the shard's LIFO.
    pub(crate) fn dealloc(&mut self, row: u32, sidecar: &ClaimSidecar) {
        debug_assert!(row != NULL_ROW, "the null row is never deallocated");
        sidecar.retire(row, self.owner);
        self.dead.push(row);
        self.live -= 1;
    }

    /// The abort path's dead-stack probe (the engine's resurrect
    /// step): the top of the shard's LIFO - the row a reverse-order
    /// resurrect pops when the revived row matches it.
    pub(crate) fn dead_top_for_abort(&self) -> Option<u32> {
        self.dead.last().copied()
    }

    /// Pop the dead-stack top on a matched resurrect (the row leaves
    /// the dead stack and returns to the shard's live bookkeeping).
    pub(crate) fn pop_dead_for_abort(&mut self) {
        if self.dead.pop().is_some() {
            self.live += 1;
        }
    }

    /// Take the shard's dead rows for the scoped-join merge: index 0
    /// of the returned slice is the oldest dead row, and the unhanded
    /// tail of the reserved fresh block follows (the frontier
    /// reconciliation needs every reserved id accounted as handed, so
    /// the never-allocated tail rows enter the serial pool as dead
    /// rows - zero-filled like fresh rows, handed out through the
    /// dead chain). The scheduler concatenates the shards' slices in
    /// owner order and hands the one list to the pool's mt_merge,
    /// which pushes in slice order - so within one shard the newest
    /// row lands closest to the chain head and the shard's own LIFO
    /// pop order survives the merge.
    pub(crate) fn take_dead_for_merge(&mut self) -> Vec<u32> {
        let mut dead = std::mem::take(&mut self.dead);
        dead.extend(self.fresh_next..self.fresh_end);
        dead
    }

    /// The shard's owner key (the scheduler's deterministic
    /// owner-order merge bookkeeping; serves the scheduler commit of
    /// this rung).
    #[allow(dead_code)]
    pub(crate) fn owner(&self) -> u32 {
        self.owner
    }
}

impl ClaimSidecar {
    /// The alloc-side revive of a shard dead row: dead -> owner in
    /// one atomic step (the row never sits free-and-visible between
    /// the pop and the claim). Returns false when the row did not
    /// carry the dead stamp (a discipline bug the debug assert
    /// surfaces).
    pub(crate) fn retire_revive(&self, row: u32, owner: u32) -> bool {
        let claims = self.claims.read().unwrap_or_else(|e| e.into_inner());
        debug_assert!((row as usize) < claims.len(), "revive beyond the cover");
        claims[row as usize]
            .compare_exchange(CLAIM_DEAD, owner, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
    }
}

// ---------------------------------------------------------------------
// The scoped-join merge (the scheduler's serial side; issue #90
// ticket (a) - "merges at scoped joins in deterministic owner order")
// ---------------------------------------------------------------------

/// Merge the shards into the serial pool at the scoped join (the
/// scheduler's serial side, after mt_close): the dead rows push onto
/// the serial dead chain in the given order (the caller concatenates
/// the shards' `take_dead_for_merge` slices in owner order - the
/// deterministic order the deviation D36 row records), the live count
/// takes the phase's delta and the fresh frontier reconciles with the
/// phase's published rows (every fresh id the phase handed out came
/// from the store's contiguous reservations, so the serial frontier
/// invariants hold exactly: maxitems == next_fresh - first_fresh).
pub(crate) fn merge_shards(pool: &mut WordPool, dead: &[u32], live_delta: i64, published: usize) {
    pool.mt_merge(dead, live_delta, published);
}

// ---------------------------------------------------------------------
// The debug-gated telemetry counters (issue #90 item 10)
// ---------------------------------------------------------------------

/// The per-phase telemetry counters (issue #90 item 10): claims
/// taken, claim conflicts, aborted claims and re-enqueues, one set
/// shared by the workers (atomic increments, Relaxed - counters
/// only). Debug-gated output behind the TRIANGLE_MT_TELEMETRY env
/// flag or a debug build; zero effect on the serial path (only the
/// parallel context holds a Telemetry). The band calibration of the
/// structural gate reads exactly these numbers.
pub(crate) struct Telemetry {
    /// Star claims that acquired their full row set.
    pub(crate) claims_taken: AtomicU64,
    /// Claim attempts that hit a claimed, dead or stale row.
    pub(crate) claim_conflicts: AtomicU64,
    /// Claims abandoned mid-operation (the rollback + release path).
    pub(crate) aborted_claims: AtomicU64,
    /// Work items re-enqueued after a failed claim.
    pub(crate) re_enqueues: AtomicU64,
    /// Queue entries dropped at pop revalidation (stale: the row
    /// was freed or never filled, or the recorded triangle/subseg
    /// died or moved while queued).
    pub(crate) stale_drops: AtomicU64,
}

impl Telemetry {
    pub(crate) fn new() -> Telemetry {
        Telemetry {
            claims_taken: AtomicU64::new(0),
            claim_conflicts: AtomicU64::new(0),
            aborted_claims: AtomicU64::new(0),
            re_enqueues: AtomicU64::new(0),
            stale_drops: AtomicU64::new(0),
        }
    }

    /// A star claim acquired its full row set.
    pub(crate) fn record_claim(&self) {
        self.claims_taken.fetch_add(1, Ordering::Relaxed);
    }

    /// A claim attempt hit a conflict.
    pub(crate) fn record_conflict(&self) {
        self.claim_conflicts.fetch_add(1, Ordering::Relaxed);
    }

    /// A claim was abandoned mid-operation.
    pub(crate) fn record_abort(&self) {
        self.aborted_claims.fetch_add(1, Ordering::Relaxed);
    }

    /// A work item was re-enqueued.
    pub(crate) fn record_re_enqueue(&self) {
        self.re_enqueues.fetch_add(1, Ordering::Relaxed);
    }

    /// A queue entry was dropped as stale at pop revalidation.
    pub(crate) fn record_stale_drop(&self) {
        self.stale_drops.fetch_add(1, Ordering::Relaxed);
    }

    /// The report (stderr) under its gate: the TRIANGLE_MT_TELEMETRY
    /// env flag or a debug build. Returns true when it printed.
    /// (Called by the scheduler's phase tail; serves the scheduler
    /// commit of this rung.)
    #[allow(dead_code)]
    pub(crate) fn report(&self, phase: &str) -> bool {
        let gated =
            std::env::var("TRIANGLE_MT_TELEMETRY").as_deref() == Ok("1") || cfg!(debug_assertions);
        if !gated {
            return false;
        }
        eprintln!(
            "triangle mt telemetry [{phase}]: claims_taken={} claim_conflicts={} aborted_claims={} re_enqueues={} stale_drops={}",
            self.claims_taken.load(Ordering::Relaxed),
            self.claim_conflicts.load(Ordering::Relaxed),
            self.aborted_claims.load(Ordering::Relaxed),
            self.re_enqueues.load(Ordering::Relaxed),
            self.stale_drops.load(Ordering::Relaxed)
        );
        true
    }
}

// ---------------------------------------------------------------------
// Tests: the claim discipline, the shard overlay, the merge order and
// the telemetry - pinned by construction, never via the C oracle; the
// scoped-thread tests double as the Miri MT subset's members.
// ---------------------------------------------------------------------

// ---------------------------------------------------------------------
// The parallel claim queues (issue #90 ticket (c), ADR 0005 section 6)
// ---------------------------------------------------------------------

/// The bucket count of C's lattice (triangle.h:502-505, D4): 4096 size
/// buckets keyed by the square of the shortest edge.
const BAD_TRI_BUCKETS: usize = 4096;

/// One bucket's intrusive list state (C's per-bucket queuefront /
/// queuetail pair): the front and tail bad-tri row ids over the
/// existing row linkage - the next link is word 5 of the badtriang
/// row (mesh/slots.rs, D4's u32 row-id mirror of C's nexttriang
/// pointer), never a queue-owned node.
struct BucketState {
    front: u32,
    tail: u32,
}

/// The concurrent claim queue of BadTriangles on the parallel path (ADR
/// 0005 section 6, the core swap-in): C's shape kept - badtriang rows
/// in the pool (payload words opaque per ADR 0003 section 4), the
/// intrusive nexttriang links, the 4096 size buckets,
/// worst-bucket-first pops (C's dequeuebadtriang 1835: the
/// highest-priority nonempty bucket, C's firstnonemptyq, holds the
/// currently-worst small-edge triangles). Parallel shape: one mutex
/// per bucket guards the intrusive list; the firstnonemptyq /
/// nextnonemptyq bookkeeping is an atomic lattice exactly mirroring
/// C's linkage pattern (`occupied` shadows C's queuefront-null test),
/// and the compound lattice transitions serialize on the lattice
/// mutex. Lock order is bucket -> lattice, always. The chain
/// invariant (occupied exactly == in the chain) keeps both of C's
/// lattice walks correct under concurrency; a pop from a stale head snapshot
/// is schedule-tolerant refinement ordering (the structural band of
/// ADR 0005 section 3), and the predecessor walk on the stale
/// bucket's emptying unlink restores the chain permutation.
/// Deliberately not built (ADR 0005 section 6): per-worker replica
/// queues with a global ordering.
pub(crate) struct BadTriClaimQueue {
    /// C m->queuefront[4096] / m->queuetail[4096]: one mutex-guarded
    /// intrusive list per bucket over the existing row linkage.
    buckets: Vec<Mutex<BucketState>>,
    /// C m->firstnonemptyq: the highest-priority nonempty bucket, -1
    /// when all queues are empty (atomic: the pop's head snapshot).
    firstnonemptyq: AtomicI32,
    /// C m->nextnonemptyq[4096]: the next lower-priority nonempty
    /// bucket after each nonempty bucket (the atomic lattice).
    nextnonemptyq: Box<[AtomicI32]>,
    /// The occupancy shadow of C's queuefront-null test: written only
    /// under the lattice mutex (a bucket's empty/nonempty transition),
    /// read on the lattice's empty-insert walk.
    occupied: Box<[AtomicBool]>,
    /// The compound-transition mutex of the lattice (bucket -> lattice
    /// is the only lock order this queue ever takes).
    lattice: Mutex<()>,
    /// The count of queued rows (the scheduler's drain predicate).
    live_rows: AtomicU64,
}

impl BadTriClaimQueue {
    /// C: the queuefront sweep and firstnonemptyq reset of
    /// enforcequality (triangle.c:7559-7561, all queues empty) - the
    /// parallel-path twin of BadTriangles::reset, taken by the
    /// scheduler at phase open.
    pub(crate) fn new() -> BadTriClaimQueue {
        BadTriClaimQueue {
            buckets: (0..BAD_TRI_BUCKETS)
                .map(|_| {
                    Mutex::new(BucketState {
                        front: NULL_ROW,
                        tail: NULL_ROW,
                    })
                })
                .collect(),
            firstnonemptyq: AtomicI32::new(-1),
            nextnonemptyq: (0..BAD_TRI_BUCKETS).map(|_| AtomicI32::new(-1)).collect(),
            occupied: (0..BAD_TRI_BUCKETS)
                .map(|_| AtomicBool::new(false))
                .collect(),
            lattice: Mutex::new(()),
            live_rows: AtomicU64::new(0),
        }
    }

    /// C: enqueuebadtriang (triangle.c:1714-1795) over the bucket
    /// mutexes. The row's payload words (the key included) are
    /// already written through the D35 store when this is called -
    /// the parallel enqueue mirror fills the row, then links it; the
    /// queue number comes from the seam's shared ladder
    /// (mesh/queues.rs bad_tri_queue_number: identical bucketing by
    /// construction). The empty-insert lattice bookkeeping is C's
    /// pattern verbatim under the lattice mutex (`occupied` in the
    /// queuefront-null test's role), taken while the bucket lock is
    /// held - the lock order bucket -> lattice, and the transition
    /// empty -> nonempty is atomic with the chain link-in.
    pub(crate) fn enqueue(&self, mesh: &Mesh, snapshot: &MtViewSnapshot, row: u32) {
        let key = f64::from_bits(mesh.par_bad_tri_word(row, 1, snapshot));
        let queuenumber = bad_tri_queue_number(key);
        debug_assert!(
            queuenumber >= 0 && (queuenumber as usize) < BAD_TRI_BUCKETS,
            "the C ladder's domain is the 4096 buckets"
        );
        let q = queuenumber as usize;
        let mut bucket = self.buckets[q].lock().unwrap_or_else(|e| e.into_inner());
        let was_empty = bucket.front == NULL_ROW;
        if was_empty {
            // Put the bad triangle at the beginning of the (empty)
            // queue.
            bucket.front = row;
        } else {
            // Add the bad triangle to the end of an already nonempty
            // queue.
            mesh.par_set_bad_tri_word(bucket.tail, 5, row as u64, snapshot);
        }
        // Maintain a pointer to the last triangle of the queue.
        bucket.tail = row;
        // Newly enqueued bad triangle has no successor in the queue.
        mesh.par_set_bad_tri_word(row, 5, NULL_ROW as u64, snapshot);
        self.live_rows.fetch_add(1, Ordering::Release);
        if was_empty {
            let _lattice = self.lattice.lock().unwrap_or_else(|e| e.into_inner());
            // Will this become the highest-priority queue?
            if queuenumber > self.firstnonemptyq.load(Ordering::Relaxed) {
                // Yes, this is the highest-priority queue.
                self.nextnonemptyq[q].store(
                    self.firstnonemptyq.load(Ordering::Relaxed),
                    Ordering::Relaxed,
                );
                self.firstnonemptyq.store(queuenumber, Ordering::Release);
            } else {
                // No, this is not the highest-priority queue. Find
                // the queue with next higher priority. The walk
                // terminates: this branch runs only below a
                // higher-priority head, and the head is occupied (the
                // chain invariant).
                let mut i = queuenumber + 1;
                while !self.occupied[i as usize].load(Ordering::Relaxed) {
                    i += 1;
                }
                // Mark the newly nonempty queue as following a
                // higher-priority queue.
                self.nextnonemptyq[q].store(
                    self.nextnonemptyq[i as usize].load(Ordering::Relaxed),
                    Ordering::Relaxed,
                );
                self.nextnonemptyq[i as usize].store(queuenumber, Ordering::Relaxed);
            }
            self.occupied[q].store(true, Ordering::Relaxed);
        }
    }

    /// C: dequeuebadtriang (triangle.c:1835-1859) over the bucket
    /// mutexes: pop the front row of the highest-priority nonempty
    /// bucket. The C NULL returns mirror as None (the -1 and 4096
    /// sentinels of D4); the row's payload words stay intact for the
    /// taker's staleness revalidation and star claim. A head snapshot
    /// can go stale between the load and the bucket lock; a drained
    /// head is always advanced by its emptier while holding that
    /// very bucket's lock, so the revalidation retry observes the
    /// new head and the loop makes progress.
    pub(crate) fn pop(&self, mesh: &Mesh, snapshot: &MtViewSnapshot) -> Option<u32> {
        loop {
            let head = self.firstnonemptyq.load(Ordering::Acquire);
            // If no queues are nonempty, return None (C's first
            // guard; the 4096 sentinel of D4 rides the same range
            // test).
            if !(0..BAD_TRI_BUCKETS as i32).contains(&head) {
                return None;
            }
            let mut bucket = self.buckets[head as usize]
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            // Revalidate under the bucket lock: a drained bucket is
            // never the live head (its emptier advanced the head
            // under this very lock), so this retry reads the new
            // head.
            if bucket.front == NULL_ROW {
                continue;
            }
            // Remove the triangle from the queue.
            let result = bucket.front;
            let next = mesh.par_bad_tri_word(result, 5, snapshot) as u32;
            bucket.front = next;
            self.live_rows.fetch_sub(1, Ordering::Release);
            // If this queue is now empty, unlink it from the lattice
            // chain under the lattice mutex (still holding the
            // bucket lock: the lock order bucket -> lattice). The
            // live head follows C's firstnonemptyq advance; a
            // stale-head pop (a higher-priority enqueue raced the
            // snapshot) walks to the drained bucket's predecessor
            // and splices it out, keeping the chain's permutation
            // invariant.
            if next == NULL_ROW {
                bucket.tail = NULL_ROW;
                let _lattice = self.lattice.lock().unwrap_or_else(|e| e.into_inner());
                self.occupied[head as usize].store(false, Ordering::Relaxed);
                if self.firstnonemptyq.load(Ordering::Relaxed) == head {
                    self.firstnonemptyq.store(
                        self.nextnonemptyq[head as usize].load(Ordering::Relaxed),
                        Ordering::Release,
                    );
                } else {
                    let mut p = self.firstnonemptyq.load(Ordering::Relaxed);
                    while self.nextnonemptyq[p as usize].load(Ordering::Relaxed) != head {
                        p = self.nextnonemptyq[p as usize].load(Ordering::Relaxed);
                    }
                    self.nextnonemptyq[p as usize].store(
                        self.nextnonemptyq[head as usize].load(Ordering::Relaxed),
                        Ordering::Relaxed,
                    );
                }
            }
            return Some(result);
        }
    }

    /// The count of queued rows (the scheduler's drain predicate; the
    /// serial twin is the badtriang pool's live_count).
    pub(crate) fn live_rows(&self) -> u64 {
        self.live_rows.load(Ordering::Acquire)
    }
}

/// The parallel BadSubsegs discipline (ADR 0005 section 6): the same
/// claim-queue treatment on ONE mutex-guarded FIFO - the volume is
/// small (subseg splits enqueue bad triangles into the claim queue
/// and the adjacent star work rides that path), so one list
/// suffices. The FIFO carries row ids only (the payload words stay
/// behind the bad_sub_seg_* accessors of the chokepoint, read by the
/// claiming worker); the serial adapter (the pool traversal of the
/// standing-queue seam, mesh/queues.rs) is untouched. flipstackers
/// and viri stay serial - the phase-serial sandwich (this rung's
/// issue #90 ruling).
pub(crate) struct BadSubsegFifo {
    /// The one mutex-guarded FIFO list of badsubseg row ids (C's
    /// badsubseg rows carry no intrusive link, so the FIFO holds the
    /// ids).
    queue: Mutex<VecDeque<u32>>,
    /// The count of queued rows (the drain predicate).
    live: AtomicU64,
}

impl BadSubsegFifo {
    /// The empty FIFO at phase open (the parallel twin of the
    /// traversal start of the serial adapter).
    pub(crate) fn new() -> BadSubsegFifo {
        BadSubsegFifo {
            queue: Mutex::new(VecDeque::new()),
            live: AtomicU64::new(0),
        }
    }

    /// Push one badsubseg row id at the FIFO's back (the
    /// mutex-guarded enqueue).
    pub(crate) fn push(&self, id: u32) {
        self.queue
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .push_back(id);
        self.live.fetch_add(1, Ordering::Release);
    }

    /// Pop the FIFO's front row id (the mutex-guarded dequeue; the
    /// taker's staleness revalidation happens on the row's words,
    /// behind the chokepoint).
    pub(crate) fn pop(&self) -> Option<u32> {
        let id = self
            .queue
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .pop_front();
        if id.is_some() {
            self.live.fetch_sub(1, Ordering::Release);
        }
        id
    }

    /// The count of queued rows (the drain predicate).
    pub(crate) fn live_rows(&self) -> u64 {
        self.live.load(Ordering::Acquire)
    }
}

// ---------------------------------------------------------------------
// The derived worker streams and the per-worker scratch (issue #90
// ticket (d), ADR 0005 sections 6-7)
// ---------------------------------------------------------------------

/// A derived location-sample worker stream (D37, ADR 0005 section 7):
/// the same LCG constants as the serial randomnation (mesh/util.rs,
/// triangle.c:1521-1525) over a per-worker state, seeded from a fixed
/// hash of the context seed with the worker key - the sampled
/// starting triangles of jump-and-march stay independent of worker
/// assignment while the serial sequence (Mesh::randomseed, D10)
/// stays exactly C's. The RNG influences no output that structural
/// validation observes (sort pivots affect cost, sampled starts
/// affect walk length, never the located triangle); exact arithmetic
/// decides the geometry.
pub(crate) struct WorkerStream {
    /// The stream's LCG state, always in the C domain [0, 714024]
    /// (the serial field's invariant, kept at the derivation).
    state: u64,
}

impl WorkerStream {
    /// The spawn-time derivation (the scheduler hands one stream to
    /// each worker): the SplitMix64 finish over the context seed
    /// mixed with the worker key - a fixed, documented derivation,
    /// not a randomness claim - reduced into the LCG's domain. The
    /// key is offset by one so worker 0 never reproduces the raw
    /// seed's neighborhood, and every worker of every T derives its
    /// own sequence from the same context seed.
    pub(crate) fn new(context_seed: u64, worker_key: u32) -> WorkerStream {
        let mixed = context_seed ^ ((worker_key as u64 + 1) << 32);
        // SplitMix64 (Steele, Lea & Flood; public domain): the fixed
        // finalizer over the mixed word.
        let mut z = mixed.wrapping_add(0x9E37_79B9_7F4A_7C15);
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        WorkerStream { state: z % 714025 }
    }

    /// The randomnation arithmetic verbatim (mesh/util.rs
    /// random_below, triangle.c:1521-1525), over the stream's own
    /// state: a bad but good-enough LCG, identical to C's.
    pub(crate) fn random_below(&mut self, choices: u32) -> u64 {
        self.state = (self.state * 1366 + 150889) % 714025;
        self.state / (714025 / (choices as u64) + 1)
    }

    /// The test seam: a stream pinned to a raw LCG state (the
    /// arithmetic-parity pin against mesh/util.rs's own pinned
    /// values).
    #[cfg(test)]
    fn from_raw_state(state: u64) -> WorkerStream {
        WorkerStream { state }
    }
}

/// One worker's scratch (issue #90 ticket (d), ADR 0005 section 6):
/// the per-worker aCute instance - the same eight-buffer shape as
/// the mesh's acute_mem (acute/pool.rs, ADR 0009), one set per
/// worker, only-grown (acute_pool_resize's only-if-smaller guard),
/// zero-filled at resize - plus the worker's derived location-sample
/// stream. No ids, no sharing (ADR 0005 section 6); the construction
/// subtree streams of section 7 belong to ticket (b) and stay serial
/// in this rung.
#[cfg(feature = "acute")] // C-parity: the aCute machinery rides the
                          // crate's one feature gate (ADR 0009)
pub(crate) struct WorkerScratch {
    /// The per-worker aCute scratch (the eight-buffer shape).
    pub(crate) acute: AcutePool,
    /// The worker's derived location-sample stream (D37).
    pub(crate) stream: WorkerStream,
}

#[cfg(feature = "acute")]
impl WorkerScratch {
    /// The spawn-time construction: the acute pool at C's own
    /// enforcequality lazy-init argument (n = 20, triangle.c:7538,
    /// the dissolved eager-construction site D23) and the derived
    /// stream from the phase's context seed with the worker key.
    pub(crate) fn new(context_seed: u64, worker_key: u32) -> WorkerScratch {
        WorkerScratch {
            acute: AcutePool::new(20),
            stream: WorkerStream::new(context_seed, worker_key),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::pool::WordPool;

    fn pool(stride_bytes: u32) -> WordPool {
        WordPool::new(stride_bytes, 4, 0, false).expect("pool")
    }

    // -- the sidecar --------------------------------------------------

    #[test]
    fn cover_grows_and_claims_follow_the_discipline() {
        let side = ClaimSidecar::new();
        side.cover(8);
        assert_eq!(side.rows_covered(), 8);
        assert_eq!(side.owner_of(3), CLAIM_FREE);
        assert!(side.try_claim(3, 1));
        assert_eq!(side.owner_of(3), 1);
        // double claim fails
        assert!(!side.try_claim(3, 2));
        // release then another owner can take it
        side.release(3, 1);
        assert!(side.try_claim(3, 2));
    }

    #[test]
    fn star_claim_is_all_or_nothing_and_sorts() {
        let side = ClaimSidecar::new();
        side.cover(16);
        // a foreign claim inside the star's range
        assert!(side.try_claim(7, 2));
        let mut star = vec![9u32, 3, 7, 3, 11];
        assert!(!side.try_claim_star(&mut star, 1));
        // everything was released: none of the star's rows is held
        assert_eq!(side.owner_of(3), CLAIM_FREE);
        assert_eq!(side.owner_of(9), CLAIM_FREE);
        assert_eq!(side.owner_of(11), CLAIM_FREE);
        assert_eq!(side.owner_of(7), 2, "the foreign claim stands");
        // without the conflict the star acquires - sorted and deduped
        let mut star = vec![9u32, 3, 3, 11];
        assert!(side.try_claim_star(&mut star, 1));
        assert_eq!(star, vec![3, 9, 11]);
        for &row in &star {
            assert_eq!(side.owner_of(row), 1);
        }
        side.release_star(&star, 1);
        for &row in &star {
            assert_eq!(side.owner_of(row), CLAIM_FREE);
        }
    }

    #[test]
    fn dead_rows_fail_claims_until_revived() {
        let side = ClaimSidecar::new();
        side.cover(8);
        side.mark_serial_dead(5);
        assert_eq!(side.owner_of(5), CLAIM_DEAD);
        assert!(!side.try_claim(5, 1), "a dead row cannot be claimed");
        // the retire path: owner -> dead atomically
        assert!(side.try_claim(2, 1));
        side.retire(2, 1);
        assert_eq!(side.owner_of(2), CLAIM_DEAD);
        // the revive path: dead -> owner in one step
        assert!(side.retire_revive(2, 1));
        assert_eq!(side.owner_of(2), 1);
    }

    #[test]
    fn claims_beyond_the_cover_fail_closed() {
        let side = ClaimSidecar::new();
        side.cover(4);
        assert!(!side.try_claim(6, 1), "an uncovered row fails the claim");
    }

    #[test]
    fn concurrent_star_claims_are_exclusive() {
        let side = ClaimSidecar::new();
        side.cover(32);
        let mut a = vec![1u32, 2, 3, 4];
        let mut b = vec![4u32, 5, 6];
        assert!(side.try_claim_star(&mut a, 1));
        assert!(!side.try_claim_star(&mut b, 2), "row 4 is owned by 1");
        assert_eq!(side.owner_of(5), CLAIM_FREE, "b released its prefix");
        // disjoint stars from two scoped workers both succeed
        let mut c = vec![20u32, 21, 22];
        let s = &side;
        std::thread::scope(|sc| {
            let w = sc.spawn(move || {
                assert!(s.try_claim_star(&mut c, 3));
            });
            let mut d = vec![30u32, 31];
            assert!(s.try_claim_star(&mut d, 4));
            w.join().unwrap();
            assert_eq!(s.owner_of(20), 3);
            assert_eq!(s.owner_of(30), 4);
        });
    }

    // -- the shard overlay --------------------------------------------

    #[test]
    fn shard_allocs_from_the_fresh_block_and_refills() {
        let mut p = pool(16);
        let rows0 = p.handed_rows_for_test();
        let stride = p.stride() as usize;
        let side = ClaimSidecar::new();
        let snap = p.mt_open();
        side.cover(snap.rows());
        let mut shard = PoolShard::new(1, 4);
        let mut snap = snap;
        let mut ids = Vec::new();
        for _ in 0..10 {
            let id = shard.alloc(&p.mt, &mut snap, stride, &side).expect("alloc");
            ids.push(id);
            // every allocated row leaves claimed for the owner
            assert_eq!(side.owner_of(id), 1);
        }
        // the first block is contiguous from the published frontier
        let first_block: Vec<u32> = ids[..4].to_vec();
        assert_eq!(
            first_block,
            (rows0 as u32..rows0 as u32 + 4).collect::<Vec<_>>()
        );
        assert_eq!(shard.live_count(), 10);
        let published = snap.rows();
        let dead = shard.take_dead_for_merge();
        // close the store first, then merge: the merge pushes the
        // serial dead chain through the serial accessors
        p.mt_close(published);
        merge_shards(&mut p, &dead, 10, published);
        // the unhanded tail of the last block (2 rows of the third
        // refill) is the merged chain's content
        assert_eq!(p.dead_head_for_test(), published as u32 - 1);
        // the serial pool continues from the reconciled frontier
        assert_eq!(p.handed_rows_for_test(), published);
    }

    #[test]
    fn shard_dead_stack_is_per_shard_lifo() {
        let mut p = pool(16);
        let stride = p.stride() as usize;
        let side = ClaimSidecar::new();
        let snap = p.mt_open();
        side.cover(snap.rows());
        let mut shard = PoolShard::new(1, 8);
        let mut snap = snap;
        let a = shard.alloc(&p.mt, &mut snap, stride, &side).expect("alloc");
        let b = shard.alloc(&p.mt, &mut snap, stride, &side).expect("alloc");
        let c = shard.alloc(&p.mt, &mut snap, stride, &side).expect("alloc");
        // dealloc order a, b, c: the LIFO revives c, b, a (D36)
        shard.dealloc(a, &side);
        shard.dealloc(b, &side);
        shard.dealloc(c, &side);
        assert_eq!(side.owner_of(a), CLAIM_DEAD);
        let r1 = shard.alloc(&p.mt, &mut snap, stride, &side).expect("alloc");
        let r2 = shard.alloc(&p.mt, &mut snap, stride, &side).expect("alloc");
        let r3 = shard.alloc(&p.mt, &mut snap, stride, &side).expect("alloc");
        assert_eq!(r1, c);
        assert_eq!(r2, b);
        assert_eq!(r3, a);
        assert_eq!(shard.live_count(), 3);
        // the dead stack drained by the revives; the merge list is
        // the unhanded tail [4, 9) of the one block
        let dead = shard.take_dead_for_merge();
        assert_eq!(dead, vec![4, 5, 6, 7, 8]);
        p.mt_close(snap.rows());
        merge_shards(&mut p, &dead, 3, snap.rows());
    }

    #[test]
    fn shard_merge_restores_the_serial_pool_invariants() {
        let mut p = pool(16);
        let stride = p.stride() as usize;
        let side = ClaimSidecar::new();
        let snap = p.mt_open();
        side.cover(snap.rows());
        // two shards, owner order 1 then 2
        let mut s1 = PoolShard::new(1, 4);
        let mut s2 = PoolShard::new(2, 4);
        let mut snap1 = snap;
        let mut snap2 = snap;
        let a = s1.alloc(&p.mt, &mut snap1, stride, &side).expect("alloc");
        let b = s1.alloc(&p.mt, &mut snap1, stride, &side).expect("alloc");
        let c = s2.alloc(&p.mt, &mut snap2, stride, &side).expect("alloc");
        assert_eq!(side.owner_of(b), 1);
        s1.dealloc(a, &side);
        s2.dealloc(c, &side);
        // live: s1 has 1 (b), s2 has 0
        let published = snap1.rows().max(snap2.rows());
        assert_eq!(published, 9, "the blocks [1..5) and [5..9) reserved");
        // owner-order concatenation: s1's dead [a] plus its unhanded
        // tail [3, 5), then s2's dead [c] plus its tail [6, 9)
        let mut dead = Vec::new();
        dead.extend(s1.take_dead_for_merge());
        dead.extend(s2.take_dead_for_merge());
        assert_eq!(dead, vec![a, 3, 4, c, 6, 7, 8]);
        p.mt_close(published);
        merge_shards(&mut p, &dead, 1, published);
        // the merged chain pops in reverse concatenation order (the
        // deterministic owner order the D36 row records), and the
        // live count and the fresh frontier are reconciled.
        assert_eq!(p.dead_head_for_test(), 8);
        let pops: Vec<u32> = (0..7).map(|_| p.alloc().expect("serial alloc")).collect();
        assert_eq!(pops, vec![8, 7, 6, c, 4, 3, a]);
        // the fresh frontier continues past the phase's rows
        let fresh = p.alloc().expect("serial alloc");
        assert_eq!(fresh as usize, published);
        // live rows: b (the phase) plus the eight serial allocs
        assert_eq!(p.live_count(), 9);
    }

    // -- the telemetry -------------------------------------------------

    #[test]
    fn telemetry_counters_accumulate() {
        let t = Telemetry::new();
        t.record_claim();
        t.record_claim();
        t.record_conflict();
        t.record_abort();
        t.record_re_enqueue();
        t.record_stale_drop();
        t.record_stale_drop();
        t.record_stale_drop();
        assert_eq!(t.claims_taken.load(Ordering::Relaxed), 2);
        assert_eq!(t.claim_conflicts.load(Ordering::Relaxed), 1);
        assert_eq!(t.aborted_claims.load(Ordering::Relaxed), 1);
        assert_eq!(t.re_enqueues.load(Ordering::Relaxed), 1);
        assert_eq!(t.stale_drops.load(Ordering::Relaxed), 3);
    }

    // ------------------------------------------------------------------
    // The parallel claim queues (issue #90 ticket (c), ADR 0005
    // section 6): by construction against the seam's shared ladder -
    // never via the C oracle.
    // ------------------------------------------------------------------

    use crate::options::Behavior;

    /// ADR 0005 section 8's auto-Send+Sync ruling of the Mesh handle
    /// (and of the D35 store), pinned by construction: the
    /// shared-refinement claims ride exactly this.
    #[test]
    fn mesh_handle_is_send_and_sync() {
        fn assert_send_sync<T: Send + Sync>() {}
        assert_send_sync::<Mesh>();
        assert_send_sync::<MtStore>();
    }

    /// The claim-queue fixture: a Mesh whose badtriang pool carries
    /// one payload-filled row per key (ids 1..=n; the pool has no
    /// sentinel; the org word carries the row id as the marker), the
    /// pool's D35 store opened for the parallel phase - exactly the
    /// phase-open fill shape.
    fn claim_mesh(b: &Behavior, keys: &[f64]) -> (Mesh, MtViewSnapshot, Vec<u32>) {
        let mut m = Mesh::new(b, 16, 2, 0, 0).expect("mesh init");
        let mut rows = Vec::new();
        for (i, k) in keys.iter().enumerate() {
            let row = m.bad_tri_alloc().expect("bad tri row");
            assert_eq!(row, i as u32 + 1, "no sentinel: the ids run from 1");
            m.set_bad_tri_key(row, *k);
            m.set_bad_tri_org(row, row);
            rows.push(row);
        }
        let snap = m.bad_tri_mt_open();
        (m, snap, rows)
    }

    /// The drain order matches the serial lattice's (the C ladder,
    /// shared): the keys of the popped rows come out smallest-first,
    /// exactly the serial adapter's chain 4094 -> 2051 -> 2047 ->
    /// 2046 -> 2044 of the mesh/queues.rs tests.
    #[test]
    fn claim_queue_drains_like_the_serial_lattice() {
        let b = Behavior::default_form();
        let keys = [0.0, 1.0, 4.0, 0.25, 2.0];
        let (mut m, snap, rows) = claim_mesh(&b, &keys);
        let q = BadTriClaimQueue::new();
        for r in &rows {
            q.enqueue(&m, &snap, *r);
        }
        assert_eq!(q.live_rows(), 5);
        let drained: Vec<f64> = (0..5)
            .map(|_| {
                let r = q.pop(&m, &snap).expect("row");
                f64::from_bits(m.par_bad_tri_word(r, 1, &snap))
            })
            .collect();
        assert_eq!(drained, vec![0.0, 0.25, 1.0, 2.0, 4.0]);
        assert_eq!(q.live_rows(), 0);
        assert!(q.pop(&m, &snap).is_none());
        // the close path hands the store back intact
        m.bad_tri_mt_close(snap.rows());
    }

    /// FIFO within one bucket: same-key rows pop in insertion order
    /// (the markers carry the ids).
    #[test]
    fn claim_queue_is_fifo_within_a_bucket() {
        let b = Behavior::default_form();
        let keys = [4.0, 4.0, 4.0];
        let (m, snap, rows) = claim_mesh(&b, &keys);
        let q = BadTriClaimQueue::new();
        for r in &rows {
            q.enqueue(&m, &snap, *r);
        }
        for expected in [1u32, 2, 3] {
            let r = q.pop(&m, &snap).expect("row");
            assert_eq!(m.par_bad_tri_word(r, 2, &snap) as u32, expected);
        }
        assert!(q.pop(&m, &snap).is_none());
    }

    /// Every row pops exactly once under two workers (Miri's thread
    /// support validates the bucket/lattice discipline at the exact
    /// level that matters, ADR 0005 section 4): the fill happens at
    /// phase open (the sandwich), the workers only drain, each with
    /// its own snapshot copy (the spawn-time hand-off).
    #[test]
    fn claim_queue_pops_every_row_once_under_two_workers() {
        let b = Behavior::default_form();
        let keys: Vec<f64> = (0..64)
            .map(|i| [0.0, 1.0, 4.0, 0.25, 2.0, 9.0, 0.0625, 2.5][i % 8])
            .collect();
        let (m, snap, rows) = claim_mesh(&b, &keys);
        let q = BadTriClaimQueue::new();
        for r in &rows {
            q.enqueue(&m, &snap, *r);
        }
        std::thread::scope(|s| {
            let drained: Vec<Vec<u32>> = (0..2)
                .map(|_| {
                    // the spawn-time snapshot hand-off: one copy per
                    // worker (MtViewSnapshot is Send, not Sync - it
                    // is a one-thread cache by design)
                    let my_snap = snap;
                    let q = &q;
                    let m = &m;
                    s.spawn(move || {
                        let mut got = Vec::new();
                        while let Some(r) = q.pop(m, &my_snap) {
                            got.push(r);
                        }
                        got
                    })
                })
                .map(|h| h.join().expect("worker"))
                .collect();
            let mut all: Vec<u32> = drained.into_iter().flatten().collect();
            assert_eq!(all.len(), 64, "every row popped");
            all.sort_unstable();
            let expected: Vec<u32> = (1..=64).collect();
            assert_eq!(all, expected, "every row exactly once, no dups");
        });
        assert_eq!(q.live_rows(), 0);
        assert!(q.pop(&m, &snap).is_none());
    }

    /// Concurrent enqueues from two workers fill the lattice safely:
    /// every enqueued row is reachable, the bucket priority order
    /// holds per key, and the total drains to the fill count (the
    /// within-bucket order across threads is schedule-tolerant, the
    /// structural band of ADR 0005 section 3).
    #[test]
    fn claim_queue_takes_concurrent_enqueues() {
        let b = Behavior::default_form();
        let keys: Vec<f64> = (0..48).map(|i| [1.0, 4.0, 0.25, 2.0][i % 4]).collect();
        let (m, snap, rows) = claim_mesh(&b, &keys);
        let q = BadTriClaimQueue::new();
        let (left, right) = rows.split_at(24);
        let left = left.to_vec();
        let right = right.to_vec();
        std::thread::scope(|s| {
            // the spawn-time snapshot hand-off: one copy per
            // worker (as above)
            let h1 = {
                let my_snap = snap;
                let q = &q;
                let m = &m;
                s.spawn(move || {
                    for r in left {
                        q.enqueue(m, &my_snap, r);
                    }
                })
            };
            let h2 = {
                let my_snap = snap;
                let q = &q;
                let m = &m;
                s.spawn(move || {
                    for r in right {
                        q.enqueue(m, &my_snap, r);
                    }
                })
            };
            h1.join().expect("worker 1");
            h2.join().expect("worker 2");
        });
        assert_eq!(q.live_rows(), 48);
        let mut drained = Vec::new();
        while let Some(r) = q.pop(&m, &snap) {
            let key = f64::from_bits(m.par_bad_tri_word(r, 1, &snap));
            drained.push(key);
        }
        assert_eq!(drained.len(), 48);
        for (key, count) in [(0.25, 12usize), (1.0, 12), (2.0, 12), (4.0, 12)] {
            assert_eq!(drained.iter().filter(|k| **k == key).count(), count);
        }
        // the priority order holds: every 0.25 precedes every 1.0,
        // every 1.0 precedes every 2.0, every 2.0 precedes every 4.0
        let rank = |k: f64| [0.25, 1.0, 2.0, 4.0].iter().position(|x| *x == k).unwrap();
        let ranks: Vec<usize> = drained.iter().map(|k| rank(*k)).collect();
        let mut sorted_ranks = ranks.clone();
        sorted_ranks.sort_unstable();
        assert_eq!(ranks, sorted_ranks, "the bucket priority order holds");
    }

    /// The release-everything / re-enqueue path (ticket (c)): a
    /// popped row re-enters its bucket with payload and linkage
    /// intact and pops again - the claim-failure retry shape.
    #[test]
    fn claim_queue_re_enqueues_a_popped_row_intact() {
        let b = Behavior::default_form();
        let keys = [1.0, 4.0];
        let (m, snap, rows) = claim_mesh(&b, &keys);
        let q = BadTriClaimQueue::new();
        for r in &rows {
            q.enqueue(&m, &snap, *r);
        }
        let first = q.pop(&m, &snap).expect("row");
        assert_eq!(
            m.par_bad_tri_word(first, 2, &snap) as u32,
            1,
            "the key-1.0 row is the head bucket's front"
        );
        // the claim failed: release and re-enqueue the same row;
        // its key puts it back at the head bucket (C's priority, the
        // shared ladder), so it pops again before the key-4.0 row
        q.enqueue(&m, &snap, first);
        let second = q.pop(&m, &snap).expect("row");
        assert_eq!(second, 1, "the re-enqueued row returns to its head bucket");
        assert_eq!(q.pop(&m, &snap), Some(2), "the lower-priority row follows");
        assert_eq!(
            f64::from_bits(m.par_bad_tri_word(first, 1, &snap)),
            1.0,
            "the payload survived the round trip"
        );
        assert!(q.pop(&m, &snap).is_none());
    }

    /// The one-mutex FIFO: push order holds under a single thread and
    /// exactly-once under two workers.
    #[test]
    fn subseg_fifo_is_fifo_and_exactly_once_under_two_workers() {
        let f = BadSubsegFifo::new();
        for id in 1..=8u32 {
            f.push(id);
        }
        assert_eq!(f.live_rows(), 8);
        assert_eq!(
            (0..4).filter_map(|_| f.pop()).collect::<Vec<_>>(),
            vec![1, 2, 3, 4],
            "the front half drains in push order"
        );
        std::thread::scope(|s| {
            let drained: Vec<Vec<u32>> = (0..2)
                .map(|_| {
                    let f = &f;
                    s.spawn(move || {
                        let mut got = Vec::new();
                        while let Some(id) = f.pop() {
                            got.push(id);
                        }
                        got
                    })
                })
                .map(|h| h.join().expect("worker"))
                .collect();
            let mut all: Vec<u32> = drained.into_iter().flatten().collect();
            all.sort_unstable();
            assert_eq!(all, vec![5, 6, 7, 8], "each remaining id exactly once");
        });
        assert_eq!(f.live_rows(), 0);
        assert!(f.pop().is_none());
    }

    // ------------------------------------------------------------------
    // The derived worker streams and the per-worker scratch (issue #90
    // ticket (d), ADR 0005 sections 6-7): by construction, the values
    // pinned against mesh/util.rs's own construction pins.
    // ------------------------------------------------------------------

    /// The derivation is per-worker and deterministic: the same
    /// (seed, key) pair reproduces its sequence exactly, different
    /// keys derive different sequences from the same seed.
    #[test]
    fn worker_streams_derive_per_worker_and_reproduce() {
        let mut a = WorkerStream::new(1, 0);
        let mut b = WorkerStream::new(1, 0);
        let mut c = WorkerStream::new(1, 1);
        let seq_a: Vec<u64> = (0..5).map(|_| a.random_below(1000)).collect();
        let seq_b: Vec<u64> = (0..5).map(|_| b.random_below(1000)).collect();
        let seq_c: Vec<u64> = (0..5).map(|_| c.random_below(1000)).collect();
        assert_eq!(seq_a, seq_b, "the same (seed, key) reproduces exactly");
        assert_ne!(
            seq_a, seq_c,
            "a different worker key derives a different sequence"
        );
    }

    /// The arithmetic is randomnation verbatim: pinned against the
    /// same raw state mesh/util.rs's test pins (state 1 -> first draw
    /// 152255 -> 152255 / 2 = 76127).
    #[test]
    fn worker_stream_matches_the_serial_lcg_arithmetic() {
        let mut s = WorkerStream::from_raw_state(1);
        assert_eq!(s.random_below(714025), 76127);
        // second draw: state (152255 * 1366 + 150889) % 714025
        let second_state = (152255u64 * 1366 + 150889) % 714025;
        assert_eq!(s.random_below(714025), second_state / 2);
    }

    /// The per-worker aCute scratch: one eight-buffer shape per
    /// worker, only-grown, zero-filled at resize (the D24 zero fill,
    /// acute_pool_resize's only-if-smaller guard).
    #[cfg(feature = "acute")]
    #[test]
    fn worker_scratch_is_per_worker_and_only_grown() {
        use crate::acute::pool::acute_pool_resize;
        let mut s1 = WorkerScratch::new(1, 0);
        let mut s2 = WorkerScratch::new(1, 1);
        // C's enforcequality lazy-init argument (n = 20, acute.c:25):
        // the size-dependent buffers start at 2n / 2n*20+40.
        assert_eq!(s1.acute.size, 20);
        assert_eq!(s1.acute.petalx.len(), 40);
        assert_eq!(s1.acute.wedges.len(), 2 * 20 * 20 + 40);
        // the growth is only-if-smaller and zero-filled
        acute_pool_resize(50, &mut s1.acute);
        assert_eq!(s1.acute.size, 50);
        assert_eq!(s1.acute.wedges.len(), 2 * 50 * 20 + 40);
        assert!(s1.acute.wedges.iter().all(|v| *v == 0.0));
        assert_eq!(s1.acute.petalx.len(), 100);
        acute_pool_resize(30, &mut s1.acute);
        assert_eq!(s1.acute.size, 50, "the resize never shrinks");
        assert_eq!(s1.acute.wedges.len(), 2040);
        // the two workers' pools are disjoint instances and their
        // streams derive differently (the per-worker shape, no
        // sharing; fixed inputs, so the comparison is deterministic)
        assert_eq!(s2.acute.wedges.len(), 840);
        let seq1: Vec<u64> = (0..5).map(|_| s1.stream.random_below(1000)).collect();
        let seq2: Vec<u64> = (0..5).map(|_| s2.stream.random_below(1000)).collect();
        assert_ne!(seq1, seq2, "the scratch instances carry their own streams");
    }
}
