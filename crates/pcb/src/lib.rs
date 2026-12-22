//! Circuit boards on top of the general `layout` engine: board terms and
//! rules go in, `layout` solves, and its answer comes back in board terms.
//! Everything crosses the outer edge as JSON; see docs/INTERFACE.md.
pub mod board;
pub mod circuit;
pub mod design;
pub mod label;
