//! The MT engine: the per-worker claim context, the store/journal/claim
//! discipline over the D35 wrapper, the work driver and the scoped
//! scheduler of the quality phase (ADR 0005, issue #90 tickets (a), (c),
//! (d); the deviation register rows D35-D38 carry the admissions).
//!
//! T=1 never reaches this module (the api dispatch routes threads == 1
//! to the serial `enforcequality` verbatim); the mirrors of the
//! transformation bodies live in `super::mirrors` and
//! `super::acute_mirrors`, generated from the serial sources by the
//! mechanical transform of this rung.

use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicI64, AtomicUsize, Ordering};
use std::sync::Mutex;

use crate::error::Error;
use crate::mesh::handles::{
    decode, decode_subseg, encode, encode_subseg, DUMMY_SUB, DUMMY_TRI, MINUS_ONE_MOD_3,
    NULL_ROW, Osub, Otri, PLUS_ONE_MOD_3,
};
use crate::mesh::pool::{MtViewSnapshot, Oom};
use crate::mesh::slots::{HalfWord, SUBSEG_MARK};
use crate::mesh::Mesh;
use crate::options::Behavior;
use crate::predicates::Vertex;

use super::{
    merge_shards, BadSubsegFifo, BadTriClaimQueue, ClaimSidecar, PoolShard, Telemetry,
    CLAIM_DEAD,
};

#[cfg(feature = "acute")]
use super::WorkerScratch;
use super::WorkerStream;

// ---------------------------------------------------------------------
// The pool indices and the mirror failure
// ---------------------------------------------------------------------

/// The tri pool's shard/sidecar index.
pub(crate) const POOL_TRI: u8 = 0;
/// The subseg pool's shard/sidecar index.
pub(crate) const POOL_SUB: u8 = 1;
/// The vertex pool's shard/sidecar index.
pub(crate) const POOL_VX: u8 = 2;
/// The badtriang pool's shard/sidecar index.
pub(crate) const POOL_BADTRI: u8 = 3;
/// The badsubseg pool's shard/sidecar index.
pub(crate) const POOL_BADSUB: u8 = 4;
/// The pool count (the shard/sidecar array arity).
pub(crate) const POOLS: usize = 5;

/// The per-pool fresh-block reservation sizes (the grow-mutex
/// amortization knob; tri rows are the hot allocation, the two queue
/// pools churn, the subseg pool allocs rarely, vertices sit between).
const BLOCK_TRI: usize = 128;
const BLOCK_SUB: usize = 32;
const BLOCK_VX: usize = 32;
const BLOCK_BADTRI: usize = 64;
const BLOCK_BADSUB: usize = 64;

/// The failure modes of a mirror call on the parallel path: the Oom of
/// an allocation, a hard error raised at a C error site, and the
/// claim-discipline conflict (the loop-head checks and the driver
/// backstop raise it; the driver unwinds the item and re-enqueues).
pub(crate) enum MirFail {
    /// A pool allocation ran out of memory.
    Oom(Oom),
    /// A C error site fired (cycle, segment recovery).
    Hard(Error),
    /// A word write hit a row claimed by another worker.
    Conflict,
}

impl From<Oom> for MirFail {
    fn from(o: Oom) -> MirFail {
        MirFail::Oom(o)
    }
}

/// The phase-bound placeholder of the user callback's RefCell (D38):
/// while the box rides the phase lock, the Behavior's RefCell holds
/// this never-unsuitable stand-in; the phase tail restores the real
/// box. The RefCell is unreachable to every other reader for the
/// whole phase (the facade hands the scheduler the `&Behavior`
/// exclusively), so the stand-in is never observed.
struct NoopUnsuitable;

impl crate::options::Unsuitable for NoopUnsuitable {
    fn is_unsuitable(
        &mut self,
        _org: crate::options::VertexSample,
        _dest: crate::options::VertexSample,
        _apex: crate::options::VertexSample,
        _area: f64,
    ) -> bool {
        false
    }
}

// ---------------------------------------------------------------------
// The phase behavior: the shared, Sync snapshot of the normalized
// options the workers read (the user callback rides separately, under
// the phase lock, per D38)
// ---------------------------------------------------------------------

/// The behavior snapshot of a parallel phase: a full copy of the
/// normalized options with the user callback removed (the box rides the
/// phase lock instead, D38's storage bound). Deref gives the mirrors
/// the exact `&Behavior` field reads of the serial bodies.
pub(crate) struct PhaseBehavior {
    b: Behavior,
}

impl std::ops::Deref for PhaseBehavior {
    type Target = Behavior;
    fn deref(&self) -> &Behavior {
        &self.b
    }
}

impl PhaseBehavior {
    /// The phase snapshot constructor: the callback-free copy of the
    /// normalized options (D38's storage bound; the box itself rides
    /// the phase lock of the shared state).
    pub(crate) fn new(b: &Behavior) -> PhaseBehavior {
        PhaseBehavior { b: b.clone_for_mt() }
    }

    /// The per-item lend copy: the driver hands a mirror entry point
    /// its own snapshot value (a method receiver cannot borrow the
    /// ctx's cfg while the mirror takes `&mut self`; the copy is the
    /// callback-free clone_for_mt pair of the same fields).
    pub(crate) fn clone_snap(&self) -> PhaseBehavior {
        PhaseBehavior {
            b: self.b.clone_for_mt(),
        }
    }

    /// The reconstructed serial `&Behavior` for the pure serial calls
    /// the mirrors keep sharing (in_lens, the acute geometry): the
    /// callback-free copy is indistinguishable to those readers.
    pub(crate) fn as_behavior(&self) -> &Behavior {
        &self.b
    }
}

// ---------------------------------------------------------------------
// The shared phase state
// ---------------------------------------------------------------------

/// The shared state of one parallel quality phase: the mesh behind the
/// five open D35 stores, the claim queues, the five sidecars, the
/// atomics of the C counters that go concurrent (steinerleft, the hull
/// delta, the live-tri count), the error slot, the telemetry counters
/// and the termination active-counter. Immutable after the spawn
/// except for its documented atomic/mutex members.
pub(crate) struct ParShared<'a> {
    /// The mesh (five open stores; every word access routes through
    /// the D35 snapshot discipline).
    pub(crate) mesh: &'a Mesh,
    /// The bad-triangle claim queue (C's 4096-bucket lattice shape).
    pub(crate) tri_queue: BadTriClaimQueue,
    /// The bad-subsegment FIFO.
    pub(crate) subseg_fifo: BadSubsegFifo,
    /// The per-pool claim sidecars.
    pub(crate) sides: [ClaimSidecar; POOLS],
    /// The telemetry counters (issue #90 item 10).
    pub(crate) telemetry: Telemetry,
    /// The atomic Steiner budget (C m->steinerleft; ADR 0005's one
    /// counter that goes concurrent).
    steinerleft: AtomicI32,
    /// The cyclefail flag (C m->phase.cyclefail, the bail of the
    /// serial loop head).
    cyclefail: AtomicBool,
    /// The hard-error slot (the first hard error wins).
    error: Mutex<Option<Error>>,
    /// The user callback under the phase lock (D38): invoked by the
    /// workers, concurrently, arbitrary order. The box is taken out of
    /// the Behavior's RefCell for the duration of the phase and
    /// returned at the phase tail.
    user_cb: Mutex<Option<Box<dyn crate::options::Unsuitable + Send + Sync>>>,
    /// The per-worker predicate tallies merge here at teardown.
    tally_out: Mutex<crate::mesh::PredTallies>,
    /// The hull-edge delta of the phase (flushed per item, rolled back
    /// on abort; written back to sizes.hullsize at teardown).
    hull_acc: AtomicI64,
    /// The live-tri count (the drain bookkeeping of the phase; stays
    /// exact because only the merge writes it back).
    live_tris: AtomicI64,
    /// The termination active-counter: a worker that finds both queues
    /// empty marks itself active and rechecks; alone between the mark
    /// and the recheck it exits.
    pub(crate) active: AtomicUsize,
    /// The workers' shard exports (the scoped-join merge input; the
    /// scheduler sorts by key for the deterministic owner order).
    pub(crate) shard_outs: Mutex<Vec<ShardOut>>,
}

impl<'a> ParShared<'a> {
    fn has_error(&self) -> bool {
        self.error.lock().unwrap_or_else(|e| e.into_inner()).is_some()
    }

    fn set_error(&self, e: Error) {
        let mut slot = self.error.lock().unwrap_or_else(|e| e.into_inner());
        if slot.is_none() {
            *slot = Some(e);
        }
    }

    fn take_error(&self) -> Option<Error> {
        self.error.lock().unwrap_or_else(|e| e.into_inner()).take()
    }
}

// ---------------------------------------------------------------------
// The per-worker context
// ---------------------------------------------------------------------

/// One worker's context: the shared state, the claim/journal book of
/// the current item, the five shards and snapshots, the per-worker
/// scratch (the flip stack, the search state, the derived RNG stream
/// of D37, the aCute scratch) and the predicate tally shard.
pub(crate) struct ParCtx<'w, 'a> {
    /// The shared phase state.
    pub(crate) shared: &'w ParShared<'a>,
    /// The worker's behavior snapshot (the callback-free copy; a
    /// worker-local value because Behavior's RefCell storage is not
    /// Sync - the shared state stays shareable, the options ride the
    /// ctx).
    pub(crate) cfg: PhaseBehavior,
    /// The worker's sidecar key (worker id + 1; never collides with
    /// CLAIM_FREE or CLAIM_DEAD).
    pub(crate) key: u32,
    /// The rows claimed for the current item ((pool, row) tags).
    claimed: HashSet<(u8, u32)>,
    /// The first-write journal: the pre-item row words of every row
    /// the item wrote (the abort replay's source).
    journal: HashMap<(u8, u32), Vec<u64>>,
    /// The rows allocated this item, in order (the abort retires
    /// them).
    alloced: Vec<(u8, u32)>,
    /// The rows killed this item, in order (the abort resurrects them,
    /// reverse order).
    killed: Vec<(u8, u32)>,
    /// The rows handed to a queue this item (the abort leaves them to
    /// the queue's own discipline; the bookkeeping release happens
    /// here).
    enqueued: Vec<(u8, u32)>,
    /// The item's hull-edge delta (rolled back on abort).
    hull_grows: i64,
    /// The conflict flag: a word write hit a foreign-claimed row.
    /// The loop-head checks and the driver backstop raise it.
    pub(crate) conflict: bool,
    /// The five shards, pool-index order.
    shards: [PoolShard; POOLS],
    /// The five store snapshots, pool-index order.
    pub(crate) snaps: [MtViewSnapshot; POOLS],
    /// The per-worker predicate tally shard.
    pub(crate) tallies: crate::mesh::PredTallies,
    /// The per-worker flip stack (the sandwich: the flipstackers pool
    /// stays serial; the mirror's flip bookkeeping runs on this
    /// scratch, reset per item).
    flip_scratch: Vec<(u64, u32)>,
    /// The mirror of m->lastflip (the scratch's top index).
    lastflip: u32,
    /// The per-worker search state (the recenttri hint and the
    /// sampling counters).
    pub(crate) search: crate::mesh::SearchState,
    /// The derived location-sample stream (D37).
    stream: WorkerStream,
    /// The per-worker aCute scratch (D23's buffers, one set per
    /// worker; only grown, zero-filled).
    #[cfg(feature = "acute")]
    pub(crate) scratch: WorkerScratch,
}

impl<'w, 'a> ParCtx<'w, 'a> {
    /// The spawn-side constructor: one context per worker, its shards
    /// empty, its snapshots the spawn-time views.
    pub(crate) fn new(
        shared: &'w ParShared<'a>,
        worker_id: u32,
        cfg: PhaseBehavior,
    ) -> ParCtx<'w, 'a> {
        let key = worker_id + 1;
        ParCtx {
            shared,
            cfg,
            key,
            claimed: HashSet::new(),
            journal: HashMap::new(),
            alloced: Vec::new(),
            killed: Vec::new(),
            enqueued: Vec::new(),
            hull_grows: 0,
            conflict: false,
            shards: [
                PoolShard::new(key, BLOCK_TRI),
                PoolShard::new(key, BLOCK_SUB),
                PoolShard::new(key, BLOCK_VX),
                PoolShard::new(key, BLOCK_BADTRI),
                PoolShard::new(key, BLOCK_BADSUB),
            ],
            snaps: shared.snapshots(),
            tallies: crate::mesh::PredTallies {
                incirclecount: 0,
                counterclockcount: 0,
                orient3dcount: 0,
                hyperbolacount: 0,
                circumcentercount: 0,
                circletopcount: 0,
            },
            flip_scratch: Vec::new(),
            lastflip: NULL_ROW,
            search: crate::mesh::SearchState {
                samples: 0,
                scoutsteps: 0,
                recenttri: None,
            },
            stream: WorkerStream::new(shared.context_seed(), key),
            #[cfg(feature = "acute")]
            scratch: WorkerScratch::new(shared.context_seed(), key),
        }
    }

    // -----------------------------------------------------------------
    // The item book: begin, end, abort
    // -----------------------------------------------------------------

    /// Open the work item's book: the per-item flip scratch resets
    /// (C's flip-stack bookkeeping is per-insert; the pool rows stay
    /// serial-owned, the scratch here is per-worker).
    fn begin_item(&mut self) {
        self.claimed.clear();
        self.journal.clear();
        self.alloced.clear();
        self.killed.clear();
        self.enqueued.clear();
        self.hull_grows = 0;
        self.conflict = false;
        self.flip_scratch.clear();
        self.lastflip = NULL_ROW;
    }

    /// Close the item's book on success: the claims release (the rows
    /// stay live in the mesh; the queue-owned rows were handed off at
    /// their enqueue).
    fn end_item_ok(&mut self) {
        self.hull_grows = 0;
        self.release_claims();
    }

    /// The abort path: replay the journal (the pre-item words of every
    /// touched row), resurrect the rows the item killed (reverse
    /// order, the shard LIFO's inverse), retire the rows the item
    /// created, roll the hull delta back, release everything.
    fn abort_item(&mut self) {
        // 1. replay the journal: every touched row returns to its
        //    pre-item words.
        for (&(pool, row), words) in &self.journal {
            self.write_row_raw(pool, row, words);
        }
        // 2. resurrect the killed rows, reverse order (the shard's
        //    dead stack unwinds exactly). The book is cloned first:
        //    the loop mutates the shards it walks over.
        let killed: Vec<(u8, u32)> = self.killed.clone();
        let key = self.key;
        for &(pool, row) in killed.iter().rev() {
            let side = &self.shared.sides[pool as usize];
            if side.retire_revive(row, key) {
                let shard = &mut self.shards[pool as usize];
                if shard.dead_top_for_abort() == Some(row) {
                    shard.pop_dead_for_abort();
                }
            }
        }
        // 3. retire the created rows (they return to the shard's dead
        //    stack; the merge hands them to the serial pool).
        let key = self.key;
        for &(pool, row) in &self.alloced {
            let side = &self.shared.sides[pool as usize];
            if side.owner_of(row) == key {
                self.shards[pool as usize].dealloc(row, side);
            }
        }
        // 4. roll the hull delta back.
        if self.hull_grows != 0 {
            self.shared.hull_acc.fetch_sub(self.hull_grows, Ordering::Relaxed);
        }
        // 5. release the star.
        self.release_claims();
        self.shared.telemetry.record_abort();
    }

    /// Release every claim of the item.
    fn release_claims(&mut self) {
        let key = self.key;
        let tags: Vec<(u8, u32)> = self.claimed.drain().collect();
        for (pool, row) in tags {
            let side = self.sides(pool);
            if side.owner_of(row) == key {
                side.release(row, key);
            }
        }
        self.claimed.clear();
    }

    // -----------------------------------------------------------------
    // The claim discipline
    // -----------------------------------------------------------------

    /// The sidecar of a pool.
    pub(crate) fn sides(&self, pool: u8) -> &ClaimSidecar {
        &self.shared.sides[pool as usize]
    }

    /// The shard of a pool.
    fn shard_mut(&mut self, pool: u8) -> &mut PoolShard {
        &mut self.shards[pool as usize]
    }

    /// Claim one row if it is not already claimed by this item: the
    /// single-row CAS of the incremental claim discipline. Returns
    /// false (and raises the conflict flag) when another worker holds
    /// the row.
    pub(crate) fn ensure_claimed(&mut self, pool: u8, row: u32) -> bool {
        let tag = (pool, row);
        if self.claimed.contains(&tag) {
            return true;
        }
        let side = self.sides(pool);
        if !side.try_claim(row, self.key) {
            self.shared.telemetry.record_conflict();
            self.conflict = true;
            return false;
        }
        self.shared.telemetry.record_claim();
        self.claimed.insert(tag);
        // The first-write journal: the pre-item words of the row.
        self.journal.insert(tag, self.read_row_raw(pool, row));
        true
    }

    /// The dead-row test of the mirrors: the sidecar's DEAD stamp (a
    /// row killed by any worker, or the serial dead chain stamped at
    /// phase open).
    pub(crate) fn is_dead_tri(&self, t: u32) -> bool {
        t == DUMMY_TRI || self.sides(POOL_TRI).owner_of(t) == CLAIM_DEAD
    }

    /// The subseg twin of `is_dead_tri`.
    pub(crate) fn is_dead_subseg(&self, ss: u32) -> bool {
        ss == DUMMY_SUB || self.sides(POOL_SUB).owner_of(ss) == CLAIM_DEAD
    }

    // -----------------------------------------------------------------
    // The word primitives: the D35 snapshot discipline
    // -----------------------------------------------------------------

    /// The raw word read (no claim, no journal): the caller holds the
    /// row's claim or owns the row.
    pub(crate) fn word(&self, pool: u8, id: u32, slot: usize) -> u64 {
        let mesh = self.shared.mesh;
        match pool {
            POOL_TRI => mesh.triangles.mt.par_word(
                id,
                slot,
                &self.snaps[POOL_TRI as usize],
                mesh.triangles.stride() as usize,
            ),
            POOL_SUB => mesh.subsegs.mt.par_word(
                id,
                slot,
                &self.snaps[POOL_SUB as usize],
                mesh.subsegs.stride() as usize,
            ),
            POOL_VX => mesh.vertices.mt.par_word(
                id,
                slot,
                &self.snaps[POOL_VX as usize],
                mesh.vertices.stride() as usize,
            ),
            POOL_BADTRI => mesh.par_bad_tri_word(
                id,
                slot,
                &self.snaps[POOL_BADTRI as usize],
            ),
            _ => mesh.badsubsegs.par_word(
                id,
                slot,
                &self.snaps[POOL_BADSUB as usize],
            ),
        }
    }

    /// The claiming word write: the row is claimed first (single-row
    /// CAS, the journal records the pre-item words on the first
    /// write), then the raw store. A failed claim raises the conflict
    /// flag and skips the store (the driver unwinds the item).
    pub(crate) fn set_word(&mut self, pool: u8, id: u32, slot: usize, w: u64) {
        if !self.ensure_claimed(pool, id) {
            return;
        }
        self.write_slot_raw(pool, id, slot, w);
    }

    /// The raw slot store (the row is claimed or owned).
    fn write_slot_raw(&self, pool: u8, id: u32, slot: usize, w: u64) {
        let mesh = self.shared.mesh;
        match pool {
            POOL_TRI => mesh.triangles.mt.par_set_word(
                id,
                slot,
                w,
                &self.snaps[POOL_TRI as usize],
                mesh.triangles.stride() as usize,
            ),
            POOL_SUB => mesh.subsegs.mt.par_set_word(
                id,
                slot,
                w,
                &self.snaps[POOL_SUB as usize],
                mesh.subsegs.stride() as usize,
            ),
            POOL_VX => mesh.vertices.mt.par_set_word(
                id,
                slot,
                w,
                &self.snaps[POOL_VX as usize],
                mesh.vertices.stride() as usize,
            ),
            POOL_BADTRI => mesh.par_set_bad_tri_word(
                id,
                slot,
                w,
                &self.snaps[POOL_BADTRI as usize],
            ),
            _ => mesh.badsubsegs.par_set_word(
                id,
                slot,
                w,
                &self.snaps[POOL_BADSUB as usize],
            ),
        }
    }

    /// The raw row read (the journal's snapshot source).
    fn read_row_raw(&self, pool: u8, id: u32) -> Vec<u64> {
        let stride = self.row_stride(pool);
        (0..stride).map(|slot| self.word(pool, id, slot)).collect()
    }

    /// The raw row write (the journal's replay target).
    fn write_row_raw(&self, pool: u8, id: u32, words: &[u64]) {
        for (slot, &w) in words.iter().enumerate() {
            self.write_slot_raw(pool, id, slot, w);
        }
    }

    /// The row stride of a pool.
    fn row_stride(&self, pool: u8) -> usize {
        let mesh = self.shared.mesh;
        match pool {
            POOL_TRI => mesh.triangles.stride() as usize,
            POOL_SUB => mesh.subsegs.stride() as usize,
            POOL_VX => mesh.vertices.stride() as usize,
            POOL_BADTRI => mesh.badtriangles.pool_stride() as usize,
            _ => mesh.badsubsegs.pool_stride() as usize,
        }
    }

    // -----------------------------------------------------------------
    // The grow-epoch snapshot sync (the seqlock's refresh arm) and
    // the claim-queue handoffs: the queue's own word ops run under
    // the badtri store's grow lock (growth cannot retire a buffer
    // under a live enqueue or pop; the lock order is grow -> bucket ->
    // lattice, the only nesting this path ever takes).
    // -----------------------------------------------------------------

    fn sync_snap(&mut self, pool: u8) {
        let mesh = self.shared.mesh;
        let stale = match pool {
            POOL_TRI => {
                self.snaps[POOL_TRI as usize].epoch != mesh.triangles.mt.current_epoch()
            }
            POOL_SUB => {
                self.snaps[POOL_SUB as usize].epoch != mesh.subsegs.mt.current_epoch()
            }
            POOL_VX => {
                self.snaps[POOL_VX as usize].epoch != mesh.vertices.mt.current_epoch()
            }
            POOL_BADTRI => {
                self.snaps[POOL_BADTRI as usize].epoch
                    != mesh.badtriangles.mt_store().current_epoch()
            }
            _ => {
                self.snaps[POOL_BADSUB as usize].epoch
                    != mesh.badsubsegs.mt_store().current_epoch()
            }
        };
        if stale {
            match pool {
                POOL_TRI => {
                    self.snaps[POOL_TRI as usize] = mesh.triangles.mt.refresh();
                }
                POOL_SUB => {
                    self.snaps[POOL_SUB as usize] = mesh.subsegs.mt.refresh();
                }
                POOL_VX => {
                    self.snaps[POOL_VX as usize] = mesh.vertices.mt.refresh();
                }
                POOL_BADTRI => {
                    self.snaps[POOL_BADTRI as usize] =
                        mesh.badtriangles.mt_store().refresh();
                }
                _ => {
                    self.snaps[POOL_BADSUB as usize] =
                        mesh.badsubsegs.mt_store().refresh();
                }
            }
        }
    }

    /// Link one bad-tri row into the claim queue under the grow lock
    /// (the enqueue of the queue's C shape, over the D35 words).
    fn enqueue_claim(&mut self, row: u32) {
        let mesh = self.shared.mesh;
        let _g = mesh.badtriangles.mt_store().lock_growth();
        self.sync_snap(POOL_BADTRI);
        let s = self.snaps[POOL_BADTRI as usize];
        self.shared.tri_queue.enqueue(mesh, &s, row);
    }

    /// Pop the worst-bucket front row under the grow lock.
    fn pop_claim(&mut self) -> Option<u32> {
        let mesh = self.shared.mesh;
        let _g = mesh.badtriangles.mt_store().lock_growth();
        self.sync_snap(POOL_BADTRI);
        let s = self.snaps[POOL_BADTRI as usize];
        self.shared.tri_queue.pop(mesh, &s)
    }

    // -----------------------------------------------------------------
    // The shard alloc/dealloc helpers (every row the mirrors create
    // or kill routes here; the deltas and the live-tri counter stay
    // exact for the scoped-join merge)
    // -----------------------------------------------------------------

    fn shard_alloc(&mut self, pool: u8) -> Result<u32, MirFail> {
        // Disjoint field borrows: the shard, the snapshot and the
        // sidecar are different fields of the ctx (the method mixins
        // above would double-borrow self).
        let mesh = self.shared.mesh;
        let side = &self.shared.sides[pool as usize];
        let shard = &mut self.shards[pool as usize];
        let snap = &mut self.snaps[pool as usize];
        let row = match pool {
            POOL_TRI => shard.alloc(
                &mesh.triangles.mt,
                snap,
                mesh.triangles.stride() as usize,
                side,
            ),
            POOL_SUB => shard.alloc(
                &mesh.subsegs.mt,
                snap,
                mesh.subsegs.stride() as usize,
                side,
            ),
            POOL_VX => shard.alloc(
                &mesh.vertices.mt,
                snap,
                mesh.vertices.stride() as usize,
                side,
            ),
            POOL_BADTRI => shard.alloc(
                mesh.badtriangles.mt_store(),
                snap,
                mesh.badtriangles.pool_stride() as usize,
                side,
            ),
            _ => shard.alloc(
                mesh.badsubsegs.mt_store(),
                snap,
                mesh.badsubsegs.pool_stride() as usize,
                side,
            ),
        }
        .map_err(MirFail::Oom)?;
        self.claimed.insert((pool, row));
        self.alloced.push((pool, row));
        if pool == POOL_TRI {
            self.shared.live_tris.fetch_add(1, Ordering::Relaxed);
        }
        Ok(row)
    }

    /// The kill path of the mirrors: a row this worker holds goes to
    /// its shard's dead stack (the sidecar stamp flips to DEAD
    /// atomically; a foreign row joins this shard's stack for the
    /// owner-order merge, its live delta negative - the signed shard
    /// accounting).
    fn shard_dealloc(&mut self, pool: u8, row: u32) {
        let key = self.key;
        let side = &self.shared.sides[pool as usize];
        debug_assert!(side.owner_of(row) == key, "dealloc of an unclaimed row");
        self.shards[pool as usize].dealloc(row, side);
        self.killed.push((pool, row));
        self.claimed.remove(&(pool, row));
        if pool == POOL_TRI {
            self.shared.live_tris.fetch_sub(1, Ordering::Relaxed);
        }
    }

    /// The teardown export: the shard outs in pool-index order (the
    /// scheduler sorts by key for the deterministic owner order).
    fn shard_out(&mut self) -> ShardOut {
        let mut deads: [Vec<u32>; POOLS] = Default::default();
        let mut deltas = [0i64; POOLS];
        for pool in 0..POOLS {
            deads[pool] = self.shards[pool].take_dead_for_merge();
            deltas[pool] = self.shards[pool].live_count();
        }
        ShardOut {
            key: self.key,
            deads,
            deltas,
        }
    }
}

impl<'a> ParShared<'a> {
    /// The spawn-time snapshot quintuple (the scheduler hands one copy
    /// to each worker context).
    fn snapshots(&self) -> [MtViewSnapshot; POOLS] {
        let mesh = self.mesh;
        [
            mesh.triangles.mt.refresh(),
            mesh.subsegs.mt.refresh(),
            mesh.vertices.mt.refresh(),
            mesh.badtriangles.mt_store().refresh(),
            mesh.badsubsegs.mt_store().refresh(),
        ]
    }

    /// The context seed of the derived worker streams (D37): the fixed
    /// hash of the run's LCG state (the serial seed of D10) with the
    /// phase marker.
    fn context_seed(&self) -> u64 {
        self.mesh.randomseed ^ 0x5eed_0000_0000_0001
    }
}

/// One worker's exported shard state (the scoped-join merge input; the
/// scheduler sorts by key for the deterministic owner order).
pub(crate) struct ShardOut {
    /// The worker's sidecar key (worker id + 1).
    pub(crate) key: u32,
    /// The dead rows per pool, the shard's LIFO order (index 0 the
    /// oldest).
    pub(crate) deads: [Vec<u32>; POOLS],
    /// The per-pool live deltas.
    pub(crate) deltas: [i64; POOLS],
}

// ---------------------------------------------------------------------
// The chokepoint accessor surface: the mirrors keep the serial method
// names (mesh/slots.rs); every twin routes through word/set_word, so
// the claim discipline, the journal and the snapshots hold at the
// same chokepoint the serial path pins.
// ---------------------------------------------------------------------

impl<'w, 'a> ParCtx<'w, 'a> {
    // -- the tri slot group ------------------------------------------

    /// The raw word of a triangle row (C `tri[slot]`).
    pub(crate) fn tri_slot(&self, t: u32, slot: usize) -> u64 {
        self.word(POOL_TRI, t, slot)
    }

    /// The claiming write (the serial set_tri_slot twin).
    pub(crate) fn set_tri_slot(&mut self, t: u32, slot: usize, w: u64) {
        self.set_word(POOL_TRI, t, slot, w);
    }

    /// The raw word of a subseg row (C `ss[slot]`).
    pub(crate) fn sub_slot(&self, s: u32, slot: usize) -> u64 {
        self.word(POOL_SUB, s, slot)
    }

    /// The claiming write (the serial set_sub_slot twin).
    pub(crate) fn set_sub_slot(&mut self, s: u32, slot: usize, w: u64) {
        self.set_word(POOL_SUB, s, slot, w);
    }

    /// The raw word of a vertex row (C `vx[comp]`), the D12
    /// infvertex routing included (the owned store is read-only in
    /// the quality phase).
    pub(crate) fn vx_slot(&self, v: u32, comp: usize) -> u64 {
        if let Some(i) = crate::mesh::slots::infvertex_index(v) {
            debug_assert!(comp < 2, "the infinite vertices carry two coordinates");
            return self.shared.mesh.infinite.infvertex_store[i][comp];
        }
        self.word(POOL_VX, v, comp)
    }

    /// The claiming write (the serial set_vx_word twin).
    pub(crate) fn set_vx_slot(&mut self, v: u32, comp: usize, w: u64) {
        self.set_word(POOL_VX, v, comp, w);
    }

    /// C org / dest / apex and the setters (mesh/slots.rs slot
    /// arithmetic verbatim).
    pub(crate) fn org(&self, o: Otri) -> u32 {
        self.tri_slot(o.tri, PLUS_ONE_MOD_3[o.orient as usize] as usize + 3) as u32
    }

    pub(crate) fn dest(&self, o: Otri) -> u32 {
        self.tri_slot(o.tri, MINUS_ONE_MOD_3[o.orient as usize] as usize + 3) as u32
    }

    pub(crate) fn apex(&self, o: Otri) -> u32 {
        self.tri_slot(o.tri, o.orient as usize + 3) as u32
    }

    pub(crate) fn set_org(&mut self, o: Otri, v: u32) {
        self.set_tri_slot(o.tri, PLUS_ONE_MOD_3[o.orient as usize] as usize + 3, v as u64);
    }

    pub(crate) fn set_dest(&mut self, o: Otri, v: u32) {
        self.set_tri_slot(
            o.tri,
            MINUS_ONE_MOD_3[o.orient as usize] as usize + 3,
            v as u64,
        );
    }

    pub(crate) fn set_apex(&mut self, o: Otri, v: u32) {
        self.set_tri_slot(o.tri, o.orient as usize + 3, v as u64);
    }

    /// The neighbor group (C tri[0..2]).
    pub(crate) fn tri_neighbor_word(&self, t: u32, edge: usize) -> u64 {
        debug_assert!(edge < 3, "triangle neighbor edge {} out of group", edge);
        self.tri_slot(t, edge)
    }

    pub(crate) fn set_tri_neighbor_word(&mut self, t: u32, edge: usize, w: u64) {
        debug_assert!(edge < 3, "triangle neighbor edge {} out of group", edge);
        self.set_tri_slot(t, edge, w);
    }

    /// The subseg group (C tri[6..8], live under -p; the pool-declared
    /// stride covers it exactly when the mesh uses segments).
    pub(crate) fn tri_subseg_word(&self, t: u32, edge: usize) -> u64 {
        debug_assert!(edge < 3, "triangle subseg edge {} out of group", edge);
        self.tri_slot(t, 6 + edge)
    }

    pub(crate) fn set_tri_subseg_word(&mut self, t: u32, edge: usize, w: u64) {
        debug_assert!(edge < 3, "triangle subseg edge {} out of group", edge);
        self.set_tri_slot(t, 6 + edge, w);
    }

    /// C sym / onext / oprev / dnext / dprev (mesh/slots.rs bodies
    /// verbatim over the claiming primitives; the row-in-space assert
    /// of the serial chokepoint becomes the claim-aware view assert).
    pub(crate) fn sym(&self, o: Otri) -> Otri {
        let n = decode(self.tri_slot(o.tri, o.orient as usize));
        self.debug_assert_tri_in_view(n.tri);
        n
    }

    pub(crate) fn sym_self(&self, o: &mut Otri) {
        *o = decode(self.tri_slot(o.tri, o.orient as usize));
        self.debug_assert_tri_in_view(o.tri);
    }

    pub(crate) fn onext(&self, o: Otri) -> Otri {
        let mut t = o.lprev();
        self.sym_self(&mut t);
        t
    }

    pub(crate) fn onext_self(&self, o: &mut Otri) {
        o.lprev_self();
        self.sym_self(o);
    }

    pub(crate) fn oprev(&self, o: Otri) -> Otri {
        let mut t = self.sym(o);
        t.lnext_self();
        t
    }

    pub(crate) fn oprev_self(&self, o: &mut Otri) {
        self.sym_self(o);
        o.lnext_self();
    }

    pub(crate) fn dnext(&self, o: Otri) -> Otri {
        let mut t = self.sym(o);
        t.lprev_self();
        t
    }

    pub(crate) fn dnext_self(&self, o: &mut Otri) {
        self.sym_self(o);
        o.lprev_self();
    }

    pub(crate) fn dprev(&self, o: Otri) -> Otri {
        let mut t = o.lnext();
        self.sym_self(&mut t);
        t
    }

    /// C bond / dissolve.
    pub(crate) fn bond(&mut self, a: Otri, b: Otri) {
        let (ab, ba) = (encode(b), encode(a));
        self.set_tri_slot(a.tri, a.orient as usize, ab);
        self.set_tri_slot(b.tri, b.orient as usize, ba);
    }

    pub(crate) fn dissolve(&mut self, o: Otri) {
        let dummy = encode(Otri {
            tri: DUMMY_TRI,
            orient: 0,
        });
        self.set_tri_slot(o.tri, o.orient as usize, dummy);
    }

    /// The claim-aware view assert: the row must sit inside the
    /// snapshot's frontier (the serial debug_assert_row_in_space of
    /// the pool chokepoint; the MT view is the refreshed snapshot).
    fn debug_assert_tri_in_view(&self, t: u32) {
        debug_assert!(
            t == DUMMY_TRI
                || (t as usize) < self.snaps[POOL_TRI as usize].rows(),
            "decoded triangle row {} outside the store view",
            t
        );
    }

    fn debug_assert_sub_in_view(&self, s: u32) {
        debug_assert!(
            s == DUMMY_SUB || (s as usize) < self.snaps[POOL_SUB as usize].rows(),
            "decoded subseg row {} outside the store view",
            s
        );
    }

    // -- the subseg primitives ---------------------------------------

    /// C spivot.
    pub(crate) fn pivot_subseg(&self, o: Osub) -> Osub {
        let n = decode_subseg(self.sub_slot(o.ss, o.orient as usize));
        self.debug_assert_sub_in_view(n.ss);
        n
    }

    pub(crate) fn pivot_subseg_self(&self, o: &mut Osub) {
        *o = decode_subseg(self.sub_slot(o.ss, o.orient as usize));
        self.debug_assert_sub_in_view(o.ss);
    }

    /// C snext.
    pub(crate) fn next_subseg(&self, o: Osub) -> Osub {
        let n = decode_subseg(self.sub_slot(o.ss, 1 - o.orient as usize));
        self.debug_assert_sub_in_view(n.ss);
        n
    }

    pub(crate) fn next_subseg_self(&self, o: &mut Osub) {
        *o = decode_subseg(self.sub_slot(o.ss, 1 - o.orient as usize));
        self.debug_assert_sub_in_view(o.ss);
    }

    pub(crate) fn subseg_org(&self, o: Osub) -> u32 {
        self.sub_slot(o.ss, 2 + o.orient as usize) as u32
    }

    pub(crate) fn subseg_dest(&self, o: Osub) -> u32 {
        self.sub_slot(o.ss, 3 - o.orient as usize) as u32
    }

    pub(crate) fn set_subseg_org(&mut self, o: Osub, v: u32) {
        self.set_sub_slot(o.ss, 2 + o.orient as usize, v as u64);
    }

    pub(crate) fn set_subseg_dest(&mut self, o: Osub, v: u32) {
        self.set_sub_slot(o.ss, 3 - o.orient as usize, v as u64);
    }

    pub(crate) fn segment_org(&self, o: Osub) -> u32 {
        self.sub_slot(o.ss, 4 + o.orient as usize) as u32
    }

    pub(crate) fn segment_dest(&self, o: Osub) -> u32 {
        self.sub_slot(o.ss, 5 - o.orient as usize) as u32
    }

    pub(crate) fn set_segment_org(&mut self, o: Osub, v: u32) {
        self.set_sub_slot(o.ss, 4 + o.orient as usize, v as u64);
    }

    pub(crate) fn set_segment_dest(&mut self, o: Osub, v: u32) {
        self.set_sub_slot(o.ss, 5 - o.orient as usize, v as u64);
    }

    /// C sbond / sdissolve.
    pub(crate) fn bond_subsegs(&mut self, a: Osub, b: Osub) {
        let (ab, ba) = (encode_subseg(b), encode_subseg(a));
        self.set_sub_slot(a.ss, a.orient as usize, ab);
        self.set_sub_slot(b.ss, b.orient as usize, ba);
    }

    pub(crate) fn dissolve_subseg(&mut self, o: Osub) {
        let dummy = encode_subseg(Osub {
            ss: DUMMY_SUB,
            orient: 0,
        });
        self.set_sub_slot(o.ss, o.orient as usize, dummy);
    }

    /// C deadsubseg (the word-level idiom; the claim sidecar's DEAD
    /// stamp is the authoritative MT state, this keeps the words
    /// C-identical for the merge).
    pub(crate) fn kill_subseg(&mut self, s: u32) {
        self.set_sub_slot(s, 1, 0);
    }

    /// C tspivot: the subsegment at the oriented edge.
    pub(crate) fn tri_subseg(&self, o: Otri) -> Osub {
        let word = self.tri_slot(o.tri, 6 + o.orient as usize);
        if word == 0 {
            return Osub {
                ss: DUMMY_SUB,
                orient: 0,
            };
        }
        let n = decode_subseg(word);
        self.debug_assert_sub_in_view(n.ss);
        n
    }

    /// C stpivot: the triangle at the oriented side.
    pub(crate) fn subseg_tri(&self, o: Osub) -> Otri {
        let word = self.sub_slot(o.ss, 6 + o.orient as usize);
        if word == 0 {
            return Otri {
                tri: DUMMY_TRI,
                orient: 0,
            };
        }
        let n = decode(word);
        self.debug_assert_tri_in_view(n.tri);
        n
    }

    /// C tsegbond.
    pub(crate) fn bond_tri_subseg(&mut self, o: Otri, s: Osub) {
        self.set_tri_slot(o.tri, 6 + o.orient as usize, encode_subseg(s));
        self.set_sub_slot(s.ss, 6 + s.orient as usize, encode(o));
    }

    /// C tsdissolve.
    pub(crate) fn dissolve_tri_subseg(&mut self, o: Otri) {
        self.set_tri_slot(o.tri, 6 + o.orient as usize, 0);
    }

    /// C ssdissolve.
    pub(crate) fn dissolve_subseg_tri(&mut self, o: Osub) {
        self.set_sub_slot(o.ss, 6 + o.orient as usize, 0);
    }

    /// The subseg boundary marker (C bnd_mark; the SUBSEG_MARK
    /// overlay).
    pub(crate) fn sub_mark(&self, s: u32) -> i32 {
        HalfWord::overlay_i32(self.sub_slot(s, 8), SUBSEG_MARK)
    }

    pub(crate) fn set_sub_mark(&mut self, s: u32, m: i32) {
        let w = self.sub_slot(s, 8);
        self.set_sub_slot(s, 8, HalfWord::merge_i32(w, SUBSEG_MARK, m));
    }

    // -- the vertex group ---------------------------------------------

    pub(crate) fn vx_x(&self, v: u32) -> f64 {
        f64::from_bits(self.vx_slot(v, 0))
    }

    pub(crate) fn vx_y(&self, v: u32) -> f64 {
        f64::from_bits(self.vx_slot(v, 1))
    }

    pub(crate) fn set_vx_x(&mut self, v: u32, x: f64) {
        self.set_vx_slot(v, 0, x.to_bits());
    }

    pub(crate) fn set_vx_y(&mut self, v: u32, y: f64) {
        self.set_vx_slot(v, 1, y.to_bits());
    }

    pub(crate) fn vx_mark(&self, v: u32) -> i32 {
        let shape = self.shared.mesh.vertex_shape;
        HalfWord::overlay_i32(self.vx_slot(v, shape.mark.word), shape.mark)
    }

    pub(crate) fn vx_set_mark(&mut self, v: u32, m: i32) {
        let shape = self.shared.mesh.vertex_shape;
        let w = self.vx_slot(v, shape.mark.word);
        self.set_vx_slot(v, shape.mark.word, HalfWord::merge_i32(w, shape.mark, m));
    }

    pub(crate) fn vx_type(&self, v: u32) -> i32 {
        let shape = self.shared.mesh.vertex_shape;
        HalfWord::overlay_i32(self.vx_slot(v, shape.vtype.word), shape.vtype)
    }

    pub(crate) fn vx_set_type(&mut self, v: u32, t: i32) {
        let shape = self.shared.mesh.vertex_shape;
        let w = self.vx_slot(v, shape.vtype.word);
        self.set_vx_slot(v, shape.vtype.word, HalfWord::merge_i32(w, shape.vtype, t));
    }

    /// The vertex2tri word (-p; the transfernodes adjacency stack's
    /// slot-role twin at the vertex row).
    pub(crate) fn vx_2tri(&self, v: u32) -> u64 {
        let shape = self.shared.mesh.vertex_shape;
        match shape.v2tri {
            Some(w) => self.vx_slot(v, w),
            None => 0,
        }
    }

    pub(crate) fn vx_set_2tri(&mut self, v: u32, w: u64) {
        if let Some(slot) = self.shared.mesh.vertex_shape.v2tri {
            self.set_vx_slot(v, slot, w);
        }
    }

    /// C: the vertex coordinate copy of the mirrors
    /// (mesh/util.rs vertex_coords; the [x, y, 0] view the predicates
    /// take).
    pub(crate) fn vertex_coords(&self, v: u32) -> Vertex {
        [self.vx_x(v), self.vx_y(v), 0.0]
    }

    // -- the area bound / attributes -----------------------------------

    pub(crate) fn tri_area_bound(&self, t: u32) -> f64 {
        f64::from_bits(self.tri_slot(t, self.shared.mesh.tri_shape.areaboundindex))
    }

    pub(crate) fn set_tri_area_bound(&mut self, t: u32, x: f64) {
        let slot = self.shared.mesh.tri_shape.areaboundindex;
        self.set_tri_slot(t, slot, x.to_bits());
    }

    // -- the pool alloc/dealloc twins -----------------------------------

    /// C maketriangle (transform.rs): alloc plus the dummy fill.
    pub(crate) fn make_triangle(&mut self, b: &PhaseBehavior) -> Result<Otri, MirFail> {
        let t = self.shard_alloc(POOL_TRI)?;
        let dummy_tri = encode(Otri {
            tri: DUMMY_TRI,
            orient: 0,
        });
        let dummy_sub = encode_subseg(Osub {
            ss: DUMMY_SUB,
            orient: 0,
        });
        for edge in 0..3 {
            self.set_tri_slot(t, edge, dummy_tri);
        }
        for corner in 0..3 {
            self.set_tri_slot(t, 3 + corner, NULL_ROW as u64);
        }
        if b.usesegments {
            for edge in 0..3 {
                self.set_tri_slot(t, 6 + edge, dummy_sub);
            }
        }
        if b.vararea {
            self.set_tri_area_bound(t, 0.0);
        }
        Ok(Otri { tri: t, orient: 0 })
    }

    /// The tri kill (serial tri_dealloc: the C deadtri idiom plus the
    /// pool return; the MT twin journals the words, kills the idiom
    /// and hands the row to the shard).
    pub(crate) fn tri_dealloc(&mut self, t: u32) {
        self.set_tri_slot(t, 1, 0);
        self.set_tri_slot(t, 3, 0);
        self.shard_dealloc(POOL_TRI, t);
    }

    /// C makesubseg (transform.rs insertsubseg's alloc): alloc plus
    /// the dummy fill.
    pub(crate) fn make_subseg(&mut self) -> Result<Osub, MirFail> {
        let s = self.shard_alloc(POOL_SUB)?;
        let dummy_sub = encode_subseg(Osub {
            ss: DUMMY_SUB,
            orient: 0,
        });
        for side in 0..2 {
            self.set_sub_slot(s, side, dummy_sub);
        }
        for i in 0..4 {
            self.set_sub_slot(s, 2 + i, NULL_ROW as u64);
        }
        for side in 0..2 {
            self.set_sub_slot(s, 6 + side, 0);
        }
        Ok(Osub { ss: s, orient: 0 })
    }

    /// The subseg kill (serial sub_dealloc: the deadsubseg idiom plus
    /// the pool return).
    pub(crate) fn sub_dealloc(&mut self, s: u32) {
        self.set_sub_slot(s, 1, 0);
        self.shard_dealloc(POOL_SUB, s);
    }

    pub(crate) fn vx_alloc(&mut self) -> Result<u32, MirFail> {
        self.shard_alloc(POOL_VX)
    }

    /// The vertex kill (serial vx_dealloc: the C freevertex idiom
    /// (type/type words) plus the pool return).
    pub(crate) fn vx_dealloc(&mut self, v: u32) {
        self.shard_dealloc(POOL_VX, v);
    }

    // -- the flip bookkeeping (per-worker scratch) -----------------------

    pub(crate) fn flip_alloc(&mut self) -> Result<u32, MirFail> {
        self.flip_scratch.push((0, NULL_ROW));
        Ok((self.flip_scratch.len() - 1) as u32)
    }

    pub(crate) fn flip_flipped_tri(&self, id: u32) -> u64 {
        self.flip_scratch[id as usize].0
    }

    pub(crate) fn set_flip_flipped_tri(&mut self, id: u32, w: u64) {
        self.flip_scratch[id as usize].0 = w;
    }

    pub(crate) fn flip_prev_flip(&self, id: u32) -> u32 {
        self.flip_scratch[id as usize].1
    }

    pub(crate) fn set_flip_prev_flip(&mut self, id: u32, prev: u32) {
        self.flip_scratch[id as usize].1 = prev;
    }

    // -- the atomics / counters ----------------------------------------

    pub(crate) fn steinerleft(&self) -> i32 {
        self.shared.steinerleft.load(Ordering::Acquire)
    }

    pub(crate) fn spend_steiner(&mut self) {
        self.shared.steinerleft.fetch_sub(1, Ordering::AcqRel);
    }

    /// The hull-edge grow (insertvertex's boundary splits): flushed
    /// to the phase accumulator immediately, rolled back on abort by
    /// the item's book.
    pub(crate) fn hull_grow(&mut self) {
        self.shared.hull_acc.fetch_add(1, Ordering::Relaxed);
        self.hull_grows += 1;
    }

    pub(crate) fn cyclefail(&self) -> bool {
        self.shared.cyclefail.load(Ordering::Acquire)
    }

    pub(crate) fn set_cyclefail(&mut self) {
        self.shared.cyclefail.store(true, Ordering::Release);
    }

    /// The D9 callback site of the parallel path (D38 storage bound):
    /// the box rides the phase lock; the workers invoke it
    /// concurrently, arbitrary order, on copied vertex data.
    pub(crate) fn invoke_user_test(
        &mut self,
        org: crate::options::VertexSample,
        dest: crate::options::VertexSample,
        apex: crate::options::VertexSample,
        area: f64,
    ) -> bool {
        let mut slot = self
            .shared
            .user_cb
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        match slot.as_mut() {
            Some(cb) => cb.is_unsuitable(org, dest, apex, area),
            None => false,
        }
    }

    pub(crate) fn badsubsegs_live(&mut self) -> u64 {
        self.shared.subseg_fifo.live_rows()
    }

    // -- the predicate wrappers (the tally shards) -----------------------

    pub(crate) fn counterclockwise(&mut self, b: &PhaseBehavior, pa: Vertex, pb: Vertex, pc: Vertex) -> f64 {
        self.tallies.counterclockcount += 1;
        crate::predicates::counterclockwise_core(b, pa, pb, pc)
    }

    pub(crate) fn incircle(
        &mut self,
        b: &PhaseBehavior,
        pa: Vertex,
        pb: Vertex,
        pc: Vertex,
        pd: Vertex,
    ) -> f64 {
        self.tallies.incirclecount += 1;
        crate::predicates::incircle_core(b, pa, pb, pc, pd)
    }

    pub(crate) fn nonregular(
        &mut self,
        b: &PhaseBehavior,
        pa: Vertex,
        pb: Vertex,
        pc: Vertex,
        pd: Vertex,
    ) -> f64 {
        self.tallies.incirclecount += 1;
        crate::predicates::nonregular_core(b, pa, pb, pc, pd)
    }

    pub(crate) fn find_circumcenter(
        &mut self,
        b: &PhaseBehavior,
        torg: Vertex,
        tdest: Vertex,
        tapex: Vertex,
        offcenter: bool,
    ) -> (f64, f64, f64, f64) {
        self.tallies.circumcentercount += 1;
        crate::predicates::find_circumcenter_core(b, torg, tdest, tapex, offcenter)
    }

    /// The runtime-indexed vertex word (C vx[comp], attributes).
    pub(crate) fn vx_real(&self, v: u32, comp: usize) -> f64 {
        f64::from_bits(self.vx_slot(v, comp))
    }

    pub(crate) fn vx_set_real(&mut self, v: u32, comp: usize, x: f64) {
        self.set_vx_slot(v, comp, x.to_bits());
    }

    /// C: the attribute interpolation of insertvertex
    /// (mesh/util.rs interpolate; the pure word-level twin).
    pub(crate) fn interpolate(
        &mut self,
        newvertex: u32,
        org: u32,
        dest: u32,
        apex: u32,
        nextras: i32,
    ) {
        let xdo = self.vx_x(dest) - self.vx_x(org);
        let ydo = self.vx_y(dest) - self.vx_y(org);
        let xao = self.vx_x(apex) - self.vx_x(org);
        let yao = self.vx_y(apex) - self.vx_y(org);
        let denominator = 0.5 / (xdo * yao - xao * ydo);
        let dx = self.vx_x(newvertex) - self.vx_x(org);
        let dy = self.vx_y(newvertex) - self.vx_y(org);
        let xi = (yao * dx - xao * dy) * (2.0 * denominator);
        let eta = (xdo * dy - ydo * dx) * (2.0 * denominator);
        let mut i = 2;
        while i < 2 + nextras {
            let v = self.vx_real(org, i as usize)
                + xi * (self.vx_real(dest, i as usize) - self.vx_real(org, i as usize))
                + eta * (self.vx_real(apex, i as usize) - self.vx_real(org, i as usize));
            self.vx_set_real(newvertex, i as usize, v);
            i += 1;
        }
    }

    /// The location-sample draw (C randomnation; the derived stream
    /// of D37 on the parallel path).
    pub(crate) fn random_below(&mut self, choices: u32) -> u32 {
        self.stream.random_below(choices) as u32
    }
}

// ---------------------------------------------------------------------
// The bad-triangle and bad-subseg row accessors and the queue handoffs
// ---------------------------------------------------------------------

impl<'w, 'a> ParCtx<'w, 'a> {
    /// C: enqueuebadtriang (triangle.c:1714-1795) over the shard and
    /// the claim queue: the row fills through the claiming accessors,
    /// then links in under the grow lock, then hands off to the queue.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn enqueue_bad_triangle(
        &mut self,
        _b: &PhaseBehavior,
        enqtri: Otri,
        minedge: f64,
        enqapex: u32,
        enqorg: u32,
        enqdest: u32,
    ) -> Result<(), MirFail> {
        let newbad = self.shard_alloc(POOL_BADTRI)?;
        self.set_bad_tri_poor_tri(newbad, encode(enqtri));
        self.set_bad_tri_key(newbad, minedge);
        self.set_bad_tri_apex(newbad, enqapex);
        self.set_bad_tri_org(newbad, enqorg);
        self.set_bad_tri_dest(newbad, enqdest);
        self.enqueue_claim(newbad);
        self.handoff(POOL_BADTRI, newbad);
        Ok(())
    }

    /// A handoff: the row leaves the item's journal and claims and
    /// becomes public (the queue's own discipline owns it).
    fn handoff(&mut self, pool: u8, row: u32) {
        self.journal.remove(&(pool, row));
        self.claimed.remove(&(pool, row));
        let key = self.key;
        let side = self.sides(pool);
        if side.owner_of(row) == key {
            side.release(row, key);
        }
        self.enqueued.push((pool, row));
    }

    /// The popped row's post-step dealloc (C pooldealloc of
    /// triangle.c:7586; no dead-row mark - the queue empties by pop).
    fn dealloc_bad_tri_row(&mut self, row: u32) {
        if !self.ensure_claimed(POOL_BADTRI, row) {
            return;
        }
        self.shard_dealloc(POOL_BADTRI, row);
    }

    // -- the badsubseg rows (3 words: enc 0, org 1, dest 2) -------------

    pub(crate) fn bad_subseg_alloc(&mut self) -> Result<u32, MirFail> {
        self.shard_alloc(POOL_BADSUB)
    }

    pub(crate) fn bad_sub_seg_enc(&self, id: u32) -> u64 {
        self.word(POOL_BADSUB, id, 0)
    }

    pub(crate) fn bad_sub_seg_org(&self, id: u32) -> u32 {
        self.word(POOL_BADSUB, id, 1) as u32
    }

    pub(crate) fn bad_sub_seg_dest(&self, id: u32) -> u32 {
        self.word(POOL_BADSUB, id, 2) as u32
    }

    pub(crate) fn set_bad_sub_seg_enc(&mut self, id: u32, encsubseg: u64) {
        self.set_word(POOL_BADSUB, id, 0, encsubseg);
    }

    pub(crate) fn set_bad_sub_seg_org(&mut self, id: u32, org: u32) {
        self.set_word(POOL_BADSUB, id, 1, org as u64);
    }

    pub(crate) fn set_bad_sub_seg_dest(&mut self, id: u32, dest: u32) {
        self.set_word(POOL_BADSUB, id, 2, dest as u64);
    }

    /// C: badsubsegdealloc (triangle.c:1299-1304): the NULL org store
    /// (the dead-row idiom) then the shard dealloc.
    pub(crate) fn dealloc_bad_subseg(&mut self, row: u32) {
        self.set_bad_sub_seg_org(row, NULL_ROW);
        self.shard_dealloc(POOL_BADSUB, row);
    }

    /// Hand a newly filled badsubseg row to the FIFO (the parallel
    /// twin of the pool membership the serial traversal walks).
    pub(crate) fn push_bad_subseg(&mut self, row: u32) {
        self.shared.subseg_fifo.push(row);
        self.handoff(POOL_BADSUB, row);
    }

    // -- the badtri row words (poor_tri 0, key 1, apex 2, org 3, dest
    //    4, next 5 - the D4 48-byte row) -------------------------------

    pub(crate) fn set_bad_tri_poor_tri(&mut self, id: u32, poortri: u64) {
        self.set_word(POOL_BADTRI, id, 0, poortri);
    }

    pub(crate) fn set_bad_tri_key(&mut self, id: u32, key: f64) {
        self.set_word(POOL_BADTRI, id, 1, key.to_bits());
    }

    pub(crate) fn set_bad_tri_apex(&mut self, id: u32, apex: u32) {
        self.set_word(POOL_BADTRI, id, 2, apex as u64);
    }

    pub(crate) fn set_bad_tri_org(&mut self, id: u32, org: u32) {
        self.set_word(POOL_BADTRI, id, 3, org as u64);
    }

    pub(crate) fn set_bad_tri_dest(&mut self, id: u32, dest: u32) {
        self.set_word(POOL_BADTRI, id, 4, dest as u64);
    }

    pub(crate) fn bad_tri_poor_tri(&self, id: u32) -> u64 {
        self.word(POOL_BADTRI, id, 0)
    }

    pub(crate) fn bad_tri_key(&self, id: u32) -> f64 {
        f64::from_bits(self.word(POOL_BADTRI, id, 1))
    }

    pub(crate) fn bad_tri_apex(&self, id: u32) -> u32 {
        self.word(POOL_BADTRI, id, 2) as u32
    }

    pub(crate) fn bad_tri_org(&self, id: u32) -> u32 {
        self.word(POOL_BADTRI, id, 3) as u32
    }

    pub(crate) fn bad_tri_dest(&self, id: u32) -> u32 {
        self.word(POOL_BADTRI, id, 4) as u32
    }

    /// The in-lens test (quality.rs in_lens) over the PhaseBehavior
    /// snapshot: in_lens is pure (copied Vertex values, no mesh
    /// access), so the mirror reconstructs the serial &Behavior it
    /// reads and calls the serial function itself - zero drift
    /// between the serial test and the parallel one.
    pub(crate) fn in_lens_par(
        &mut self,
        b: &PhaseBehavior,
        eorg: [f64; 3],
        edest: [f64; 3],
        eapex: [f64; 3],
    ) -> bool {
        let full = b.as_behavior();
        crate::algorithm::quality::in_lens(full, eorg, edest, eapex)
    }
}

// ----------------------------------------------------------------------
// The work driver: pop, seed-claim, mirror, post-step; the conflict
// path unwinds and re-enqueues (ticket (c)).
// ----------------------------------------------------------------------

enum WorkItem {
    Tri(u32),
    Sub(u32),
}

impl<'w, 'a> ParCtx<'w, 'a> {
    /// One bad-triangle work item: the serial loop body of
    /// enforcequality (refine.rs) - dequeue, splittriangle, the
    /// cyclefail bail, the badsubseg re-enqueue arm, the dealloc arm.
    fn tri_item(&mut self, row: u32) -> Result<(), MirFail> {
        let badotri = decode(self.bad_tri_poor_tri(row));
        if !self.is_dead_tri(badotri.tri) && !self.ensure_claimed(POOL_TRI, badotri.tri) {
            return Err(MirFail::Conflict);
        }
        let cfg = self.cfg.clone_snap();
        self.split_triangle(&cfg, row)?;
        // A conflict detected inside the mirror (a loop-head check or
        // the driver backstop): the item unwinds whole - the post-step
        // must not run on the half-journaled state.
        if self.conflict {
            return Err(MirFail::Conflict);
        }
        if self.shared.cyclefail.load(Ordering::Acquire) {
            return Err(MirFail::Hard(Error::SegmentRecovery(
                crate::error::SegmentRecoveryKind::Cycle,
            )));
        }
        // C: the queue logic of the loop tail (triangle.c:7577-7586).
        if self.badsubsegs_live() > 0 {
            // Put bad triangle back in queue for another try later.
            self.enqueue_claim(row);
        } else {
            // Return the bad triangle to the pool.
            self.dealloc_bad_tri_row(row);
        }
        Ok(())
    }

    /// One encroached-subsegment work item (split_encroached_item of
    /// mirrors.rs; triflaws is always true on this path - the pre-phase
    /// serial split ran at phase open).
    fn sub_item(&mut self, row: u32) -> Result<(), MirFail> {
        let cfg = self.cfg.clone_snap();
        self.split_encroached_item(&cfg, true, row)?;
        if self.conflict {
            return Err(MirFail::Conflict);
        }
        if self.shared.cyclefail.load(Ordering::Acquire) {
            return Err(MirFail::Hard(Error::SegmentRecovery(
                crate::error::SegmentRecoveryKind::Cycle,
            )));
        }
        Ok(())
    }

    fn drive_item(&mut self, item: WorkItem) {
        self.begin_item();
        let r = match item {
            WorkItem::Tri(row) => self.tri_item(row),
            WorkItem::Sub(row) => self.sub_item(row),
        };
        match r {
            Ok(()) => self.end_item_ok(),
            Err(MirFail::Conflict) => {
                self.abort_item();
                self.shared.telemetry.record_re_enqueue();
                match item {
                    WorkItem::Tri(row) => self.enqueue_claim(row),
                    WorkItem::Sub(row) => self.shared.subseg_fifo.push(row),
                }
            }
            Err(MirFail::Oom(_)) => {
                self.shared.set_error(Error::OutOfMemory);
            }
            Err(MirFail::Hard(e)) => {
                self.shared.set_error(e);
            }
        }
    }
}

// ----------------------------------------------------------------------
// The scheduler: the phase open (serial, the stores dormant), the
// scoped T workers, the scoped-join merge (deterministic owner
// order), the writebacks.
// ----------------------------------------------------------------------

fn worker_main(shared: &ParShared, worker_id: u32, cfg: PhaseBehavior) {
    let mut ctx = ParCtx::new(shared, worker_id, cfg);
    loop {
        if shared.has_error()
            || shared.cyclefail.load(Ordering::Acquire)
            || shared.steinerleft.load(Ordering::Acquire) == 0
        {
            break;
        }
        // The subseg FIFO is prioritized (C drains encroached subsegs
        // before quality work; the FIFO's rows cannot conflict).
        if let Some(row) = shared.subseg_fifo.pop() {
            ctx.drive_item(WorkItem::Sub(row));
            continue;
        }
        if let Some(row) = ctx.pop_claim() {
            ctx.drive_item(WorkItem::Tri(row));
            continue;
        }
        // Both queues drained: exit only when alone between the mark
        // and the recheck (the active-counter termination; a racing
        // enqueue unmarks and the loop takes the item).
        shared.active.fetch_add(1, Ordering::AcqRel);
        if shared.subseg_fifo.live_rows() == 0
            && shared.tri_queue.live_rows() == 0
            && shared.active.load(Ordering::Acquire) == 1
        {
            shared.active.fetch_sub(1, Ordering::AcqRel);
            break;
        }
        shared.active.fetch_sub(1, Ordering::AcqRel);
    }
    // The teardown: tallies and shards export for the scoped-join
    // merge (owner order); the per-pool live deltas are the shards'
    // live counts.
    {
        let mut t = shared.tally_out.lock().unwrap_or_else(|e| e.into_inner());
        t.incirclecount += ctx.tallies.incirclecount;
        t.counterclockcount += ctx.tallies.counterclockcount;
        t.orient3dcount += ctx.tallies.orient3dcount;
        t.hyperbolacount += ctx.tallies.hyperbolacount;
        t.circumcentercount += ctx.tallies.circumcentercount;
        t.circletopcount += ctx.tallies.circletopcount;
    }
    let out = ctx.shard_out();
    shared.shard_outs.lock().unwrap_or_else(|e| e.into_inner()).push(out);
}

/// The parallel quality phase (the MT twin of refine.rs
/// enforcequality): the serial head verbatim (the encroached-subseg
/// repair and the initial bad-triangle fill run serially, the
/// sandwich of ADR 0005 section 3), then the drain of the serial
/// queue into the claim queue (the D35 mode rule: the serial dequeue
/// runs while the stores are still dormant), the five stores open, the
/// scoped T workers, the scoped-join merge in deterministic owner
/// order and the counter writebacks.
pub(crate) fn enforce_quality_mt(m: &mut Mesh, b: &Behavior) -> Result<(), Error> {
    use crate::algorithm::refine as serial;

    // ---- the serial head, verbatim (triangle.c:7532-7564) ----
    m.badsubsegs.restart();
    serial::tally_encroached_subsegs(m, b)?;
    serial::split_encroached_subsegs(m, b, false)?;
    if !((b.minangle > 0.0) || b.vararea || b.fixedarea || b.usertest) {
        return Ok(());
    }
    m.badtriangles.restart();
    m.badtriangles.reset();
    serial::tally_faces(m, b)?;
    m.flip_restart();
    m.phase.checkquality = true;

    // ---- the drain (before the stores open: the D35 mode rule) ----
    let drained: Vec<u32> = {
        let mut rows = Vec::new();
        while let Some(row) = m.dequeue_bad_triangle() {
            rows.push(row);
        }
        rows
    };

    // ---- the phase open: five stores, five sidecars, the serial
    //      dead chains stamped ----
    let tri_snap = m.triangles.mt_open();
    let sub_snap = m.subsegs.mt_open();
    let vx_snap = m.vertices.mt_open();
    let badtri_snap = m.bad_tri_mt_open();
    let badsub_snap = m.badsubsegs.mt_open();

    let tri_side = ClaimSidecar::new();
    let sub_side = ClaimSidecar::new();
    let vx_side = ClaimSidecar::new();
    let badtri_side = ClaimSidecar::new();
    let badsub_side = ClaimSidecar::new();
    for (side, rows) in [
        (&tri_side, tri_snap.rows()),
        (&sub_side, sub_snap.rows()),
        (&vx_side, vx_snap.rows()),
        (&badtri_side, badtri_snap.rows()),
        (&badsub_side, badsub_snap.rows()),
    ] {
        side.cover(rows);
    }
    for &row in &m.triangles.mt_serial_dead_rows() {
        tri_side.mark_serial_dead(row);
    }
    for &row in &m.subsegs.mt_serial_dead_rows() {
        sub_side.mark_serial_dead(row);
    }
    for &row in &m.vertices.mt_serial_dead_rows() {
        vx_side.mark_serial_dead(row);
    }
    for &row in &m.badtriangles.mt_serial_dead_rows() {
        badtri_side.mark_serial_dead(row);
    }
    for &row in &m.badsubsegs.mt_serial_dead_rows() {
        badsub_side.mark_serial_dead(row);
    }

    // ---- the shared phase state ----
    let threads = b.threads.max(1);
    let steiner = m.steinerleft;
    let hull_base = m.sizes.hullsize;
    let user_box: Option<Box<dyn crate::options::Unsuitable + Send + Sync>> =
        b.user_func.as_ref().map(|slot| {
            let noop: Box<dyn crate::options::Unsuitable + Send + Sync> =
                Box::new(NoopUnsuitable);
            std::mem::replace(&mut *slot.borrow_mut(), noop)
        });
    let shared = ParShared {
        mesh: m,
        tri_queue: BadTriClaimQueue::new(),
        subseg_fifo: BadSubsegFifo::new(),
        sides: [tri_side, sub_side, vx_side, badtri_side, badsub_side],
        telemetry: Telemetry::new(),
        steinerleft: AtomicI32::new(steiner),
        cyclefail: AtomicBool::new(false),
        error: Mutex::new(None),
        user_cb: Mutex::new(user_box),
        tally_out: Mutex::new(crate::mesh::PredTallies {
            incirclecount: 0,
            counterclockcount: 0,
            orient3dcount: 0,
            hyperbolacount: 0,
            circumcentercount: 0,
            circletopcount: 0,
        }),
        hull_acc: AtomicI64::new(0),
        live_tris: AtomicI64::new(0),
        active: AtomicUsize::new(0),
        shard_outs: Mutex::new(Vec::new()),
    };

    // ---- the drain's enqueues (the stores are open; the rows'
    //      payload words were written by the serial fill) ----
    for &row in &drained {
        shared.tri_queue.enqueue(shared.mesh, &badtri_snap, row);
    }

    // ---- the scoped workers ----
    // The behavior snapshot rides the ctx, not the shared state:
    // Behavior's RefCell storage is not Sync, so each worker owns its
    // callback-free copy (D38's phase-bound box ride is separate, under
    // the phase lock).
    let cfgs: Vec<PhaseBehavior> = (0..threads).map(|_| PhaseBehavior::new(b)).collect();
    std::thread::scope(|s| {
        for (wid, cfg) in cfgs.into_iter().enumerate() {
            let shared = &shared;
            s.spawn(move || worker_main(shared, wid as u32, cfg));
        }
    });

    // ---- the report (the telemetry gate) ----
    shared.telemetry.report("enforce_quality");

    // ---- the phase-close reads: everything the writebacks need
    //      leaves `shared` here; the shared reborrow of `m` ends
    //      before the stores close ----
    let mut outs = std::mem::take(
        &mut *shared.shard_outs.lock().unwrap_or_else(|e| e.into_inner()),
    );
    outs.sort_by_key(|o| o.key);
    let steiner_out = shared.steinerleft.load(Ordering::Acquire);
    let hull_delta = shared.hull_acc.load(Ordering::Acquire);
    let (t_inc, t_ccw, t_o3d, t_hyp, t_cc, t_ct) = {
        let t = shared.tally_out.lock().unwrap_or_else(|e| e.into_inner());
        (
            t.incirclecount,
            t.counterclockcount,
            t.orient3dcount,
            t.hyperbolacount,
            t.circumcentercount,
            t.circletopcount,
        )
    };
    let cyclefail_out = shared.cyclefail.load(Ordering::Acquire);
    let error_out = shared.take_error();
    let user_box_out = shared
        .user_cb
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .take();
    drop(shared);

    // ---- the phase close: the five stores return to the serial
    //      rule BEFORE the merge (mt_merge's dormant debug guard) ----
    let published = [
        tri_snap.rows(),
        sub_snap.rows(),
        vx_snap.rows(),
        badtri_snap.rows(),
        badsub_snap.rows(),
    ];
    m.triangles.mt_close(published[0]);
    m.subsegs.mt_close(published[1]);
    m.vertices.mt_close(published[2]);
    m.bad_tri_mt_close(published[3]);
    m.badsubsegs.mt_close(published[4]);

    // ---- the scoped-join merge (deterministic owner order) ----
    for pool in 0..POOLS {
        let mut dead: Vec<u32> = Vec::new();
        let mut delta: i64 = 0;
        for out in outs.iter() {
            dead.extend(out.deads[pool].iter().copied());
            delta += out.deltas[pool];
        }
        match pool {
            0 => merge_shards(&mut m.triangles, &dead, delta, published[pool]),
            1 => merge_shards(&mut m.subsegs, &dead, delta, published[pool]),
            2 => merge_shards(&mut m.vertices, &dead, delta, published[pool]),
            3 => m.badtriangles.mt_merge(&dead, delta, published[pool]),
            _ => m.badsubsegs.mt_merge(&dead, delta, published[pool]),
        }
    }

    // ---- the writebacks ----
    m.steinerleft = steiner_out;
    m.sizes.hullsize = hull_base + hull_delta;
    m.tallies.incirclecount += t_inc;
    m.tallies.counterclockcount += t_ccw;
    m.tallies.orient3dcount += t_o3d;
    m.tallies.hyperbolacount += t_hyp;
    m.tallies.circumcentercount += t_cc;
    m.tallies.circletopcount += t_ct;
    // The user box returns to the Behavior's RefCell first (D38's
    // phase-bound ride ends here whatever the phase result; the
    // serial readers see it again).
    if let Some(slot) = &b.user_func {
        if let Some(boxed) = user_box_out {
            *slot.borrow_mut() = boxed;
        }
    }
    if cyclefail_out {
        return Err(Error::SegmentRecovery(crate::error::SegmentRecoveryKind::Cycle));
    }
    match error_out {
        Some(e) => Err(e),
        None => Ok(()),
    }
}
