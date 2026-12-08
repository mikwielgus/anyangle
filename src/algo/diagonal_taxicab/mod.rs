// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0
//! Diagonal taxicab rendering (deciding on a 45° embedding into the plane)

use alloc::vec::Vec;
use i_triangle::i_overlay::{
    core::integer::OverlayInt,
    i_shape::int::{IntPoint, path::ContourExtension},
};

mod dijkstra;
pub use dijkstra::*;

mod minflip;
pub use minflip::*;

mod subdivide;
pub use subdivide::*;

/// Check if a point is contained in the intersection of the listed simple polygons.
/// Assumes (but doesn't require) the polygons are distinct for efficiency reasons.
fn check_contained_in_all<'a, Scalar>(
    point: [Scalar; 2],
    intersection: impl IntoIterator<Item = &'a Vec<IntPoint<Scalar>>>,
) -> bool
where
    Scalar: OverlayInt + 'a,
{
    let point: IntPoint<Scalar> = point.into();
    intersection
        .into_iter()
        .all(|polygon| polygon.contains_point(point))
}
