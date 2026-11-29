//! The mirrors of the serial transformation bodies on the parallel
//! path (issue #90 tickets (c), (d)): the mechanical transform of the
//! `&mut Mesh` transliterations into `ParCtx` methods - the same C
//! bodies, the same call shapes, routed through the D35 store
//! wrapper's claim discipline instead of the serial `&mut` rule.
//!
//! (Transitional stub: the generated mirrors land in the integration
//! commits of this rung; the engine compiles against this surface.)

use super::engine::{MirFail, ParCtx, PhaseBehavior};

impl<'w, 'a> ParCtx<'w, 'a> {
    /// The mirror of refine.rs split_triangle (triangle.c:7420-7575):
    /// the circumcenter/Steiner split of one bad triangle.
    pub(crate) fn split_triangle(
        &mut self,
        _b: &PhaseBehavior,
        _badtri: u32,
    ) -> Result<(), MirFail> {
        todo!("the generated mirror lands with the mirrors commit")
    }

    /// The mirror of the one-item body of refine.rs
    /// split_encroached_subsegs (triangle.c:7200-7420): the split of
    /// one encroached subsegment.
    pub(crate) fn split_encroached_item(
        &mut self,
        _b: &PhaseBehavior,
        _triflaws: bool,
        _badsub: u32,
    ) -> Result<(), MirFail> {
        todo!("the generated mirror lands with the mirrors commit")
    }
}
