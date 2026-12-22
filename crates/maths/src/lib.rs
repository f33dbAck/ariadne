//! Pure maths: shapes and gaps, graphs and paths, and minimisation.
//!
//! Each family of algorithms sits behind a trait ([`graph::ShortestPath`],
//! [`minimise::Minimiser`]), so a newly published method can be added next to
//! the current one and swapped in without touching the callers.
//! Lengths have no unit here.
pub mod field;
pub mod geom;
pub mod graph;
pub mod minimise;
pub mod rng;
