//! Constrained arrangement and routing.
//!
//! *Bodies* are arranged in a *space* made of one or more *sheets*, and their
//! *terminals* are linked in *groups* by *paths*, which change sheet through
//! *joints*. *Limits* say how close things may come. What a body or a path
//! stands for is up to the caller: pipes, corridors and circuit boards all fit.
pub mod arrange;
pub mod check;
pub mod compact;
pub mod coupling;
pub mod fill;
pub mod label;
pub mod model;
pub mod nest;
pub mod pair;
pub mod route;
pub mod solve;
pub mod widen;
