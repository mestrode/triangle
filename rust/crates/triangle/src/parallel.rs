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

use crate::mesh::handles::NULL_ROW;
use crate::mesh::pool::{MtStore, MtViewSnapshot, Oom, WordPool};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::RwLock;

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
    /// live-count delta contribution.
    live: u64,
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

    /// The shard's live-row count (the merge bookkeeping).
    pub(crate) fn live_count(&self) -> u64 {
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
        debug_assert!(sidecar.try_claim(id, self.owner), "fresh block claim race");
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
}

impl Telemetry {
    pub(crate) fn new() -> Telemetry {
        Telemetry {
            claims_taken: AtomicU64::new(0),
            claim_conflicts: AtomicU64::new(0),
            aborted_claims: AtomicU64::new(0),
            re_enqueues: AtomicU64::new(0),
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
            "triangle mt telemetry [{phase}]: claims_taken={} claim_conflicts={} aborted_claims={} re_enqueues={}",
            self.claims_taken.load(Ordering::Relaxed),
            self.claim_conflicts.load(Ordering::Relaxed),
            self.aborted_claims.load(Ordering::Relaxed),
            self.re_enqueues.load(Ordering::Relaxed)
        );
        true
    }
}

// ---------------------------------------------------------------------
// Tests: the claim discipline, the shard overlay, the merge order and
// the telemetry - pinned by construction, never via the C oracle; the
// scoped-thread tests double as the Miri MT subset's members.
// ---------------------------------------------------------------------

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
        assert_eq!(t.claims_taken.load(Ordering::Relaxed), 2);
        assert_eq!(t.claim_conflicts.load(Ordering::Relaxed), 1);
        assert_eq!(t.aborted_claims.load(Ordering::Relaxed), 1);
        assert_eq!(t.re_enqueues.load(Ordering::Relaxed), 1);
    }
}
