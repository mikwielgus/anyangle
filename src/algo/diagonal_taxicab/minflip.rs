// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0
//! Diagonal taxicab rendering by minimal flipping

use alloc::vec::Vec;

use i_triangle::i_overlay::core::{
    integer::OverlayInt, overlay::ShapeType, relate::PredicateOverlay,
};

use numlike::alg::ToringKit;
use numlike::elem::IsZero;
use numlike::fns::Abs;

use super::check_contained_in_all;
use crate::math::diagonal_taxicab::*;

/// Rendering a diagonal taxicab route by minimizing flipping of path direction along the way.
/// It is recommended to nest this in a [`render_subdivide`](super::render_subdivide) invocation.
///
/// ## Preconditions
/// * `poly_area` must be a convex polygon
/// * `endpoints` need to be contained in the polygon (excl. its boundary, inflate it if necessary)
///
/// ## Other arguments
/// * `init_mode` decides the initial [`CurrentMode`] which should be tried (and gets flipped if it fails)
pub fn render_by_minflip<Scalar>(
    poly_area: &[[Scalar; 2]],
    [start_point, end_point]: &[[Scalar; 2]; 2],
    init_mode: CurrentMode,
) -> Option<Vec<[Scalar; 2]>>
where
    Scalar: Abs<Output = Scalar> + ToringKit + OverlayInt + TryInto<usize>,
{
    let mut mode = init_mode;

    let [[pt_startx, pt_starty], [pt_endx, pt_endy]] = [*start_point, *end_point];
    let dgtc_polygon_data = PolygonData::new([pt_endx - pt_startx, pt_endy - pt_starty])?;
    let norm = dgtc_polygon_data.norm();

    let mut intersections = None;
    {
        let dgtc_polygon: Vec<_> = dgtc_polygon_data
            .polygon()
            .iter()
            .map(|i| [i[0] + pt_startx, i[1] + pt_starty].into())
            .collect();
        let mut overlay = PredicateOverlay::new(dgtc_polygon.len() + poly_area.len());
        let poly_area: Vec<_> = poly_area.iter().map(|i| (*i).into()).collect();
        overlay.add_contour(&poly_area, ShapeType::Clip);
        overlay.add_contour(&dgtc_polygon, ShapeType::Subject);

        if !overlay.intersects() {
            return None;
        }

        // check if subject is completely within clip
        if !overlay.within() {
            intersections = Some(poly_area);
        }
        // handled separately via norm
        //intersections.push(dgtc_polygon);
    }
    let intersections = intersections;
    let dgtc_directions = dgtc_polygon_data.directions();

    let mut points: Vec<[Scalar; 2]> = Vec::with_capacity(
        TryInto::<usize>::try_into(norm.along_axis).ok()?
            + TryInto::<usize>::try_into(norm.diagonal).ok()?,
    );
    let mut last_point = *start_point;
    let mut norm = *norm;

    while !norm.is_zero() {
        points.push(last_point);

        let try_mode = |mode: CurrentMode| {
            let mut new_point = last_point;
            new_point[0] += dgtc_directions[mode][0];
            new_point[1] += dgtc_directions[mode][1];
            if !norm[mode].is_zero() && check_contained_in_all(new_point, &intersections) {
                Some((norm - Norm::unit_towards(mode), new_point))
            } else {
                None
            }
        };

        // 1st try: `mode`
        if let Some((new_norm, new_point)) = try_mode(mode) {
            norm = new_norm;
            last_point = new_point;
            continue;
        }

        // 2nd try: `!mode`
        mode = !mode;
        if let Some((new_norm, new_point)) = try_mode(mode) {
            norm = new_norm;
            last_point = new_point;
        } else {
            // unable to progress further
            return None;
        }
    }
    points.push(last_point);

    Some(points)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn direct_simple() {
        let half = 10;
        let full = 20;
        assert_eq!(
            render_by_minflip::<i64>(
                &[
                    [-1, -1],
                    [half + 1, -1],
                    [half + 1, full + 1],
                    [-1, full + 1],
                ],
                &[[0, 0], [half, full]],
                CurrentMode::AlongAxis,
            ),
            Some(vec![
                [0, 0],
                [0, 1],
                [0, 2],
                [0, 3],
                [0, 4],
                [0, 5],
                [0, 6],
                [0, 7],
                [0, 8],
                [0, 9],
                [0, 10],
                [1, 11],
                [2, 12],
                [3, 13],
                [4, 14],
                [5, 15],
                [6, 16],
                [7, 17],
                [8, 18],
                [9, 19],
                [10, 20]
            ]),
        );
        assert_eq!(
            render_by_minflip::<i64>(
                &[
                    [-1, -1],
                    [half + 1, -1],
                    [half + 1, full + 1],
                    [-1, full + 1],
                ],
                &[[0, 0], [half, full]],
                CurrentMode::Diagonal,
            ),
            Some(vec![
                [0, 0],
                [1, 1],
                [2, 2],
                [3, 3],
                [4, 4],
                [5, 5],
                [6, 6],
                [7, 7],
                [8, 8],
                [9, 9],
                [10, 10],
                [10, 11],
                [10, 12],
                [10, 13],
                [10, 14],
                [10, 15],
                [10, 16],
                [10, 17],
                [10, 18],
                [10, 19],
                [10, 20]
            ]),
        );
    }
}
