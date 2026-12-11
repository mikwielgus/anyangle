// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0
//! Diagonal taxicab rendering by minimal flipping

use alloc::{vec, vec::Vec};

use i_triangle::i_overlay::core::{
    integer::OverlayInt, overlay::ShapeType, relate::PredicateOverlay,
};
use numlike::{alg::ToringKit, elem::IsZero, fns::Abs};

use super::*;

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
    poly_area: Option<&[[Scalar; 2]]>,
    [start_point, end_point]: &[[Scalar; 2]; 2],
    init_mode: CurrentMode,
) -> Option<(Vec<[Scalar; 2]>, CurrentMode)>
where
    Scalar: Abs<Output = Scalar> + ToringKit + OverlayInt,
{
    let mut mode = init_mode;

    let [[pt_startx, pt_starty], [pt_endx, pt_endy]] = [*start_point, *end_point];
    let dgtc_polygon_data = PolygonData::new([pt_endx - pt_startx, pt_endy - pt_starty])?;
    let coord_trm = dgtc_polygon_data.directions().coord_transform_matrices();
    let norm = dgtc_polygon_data.norm();

    let mut intersections = None;
    if let Some(poly_area) = poly_area {
        let dgtc_polygon: Vec<_> = dgtc_polygon_data
            .polygon()
            .iter()
            .map(|i| coord_trm.normal2dgtc(&[i[0] + pt_startx, i[1] + pt_starty]).into())
            .collect();
        let mut overlay = PredicateOverlay::new(dgtc_polygon.len() + poly_area.len());
        let poly_area: Vec<_> = poly_area.iter().map(|i| coord_trm.normal2dgtc(i).into()).collect();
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

    let start_point = coord_trm.normal2dgtc(start_point);
    //let end_point = coord_trm.normal2dgtc(end_point);
    let mut points: Vec<[Scalar; 2]> = vec![start_point];
    let mut last_point = start_point;
    let mut norm = *norm;

    while !norm.is_zero() {
        let try_mode = |mode: CurrentMode| {
            let mut new_point = last_point;
            let mode_idx: usize = mode_to_dgtc_axis(mode).into();
            new_point[mode_idx] += Scalar::one();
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
        //   add the point only if we change the direction
        if points.len() != 1 || *points.last().unwrap() != last_point {
            points.push(last_point);
        }
        if let Some((new_norm, new_point)) = try_mode(mode) {
            norm = new_norm;
            last_point = new_point;
        } else {
            // unable to progress further
            return None;
        }
    }
    points.push(last_point);

    for i in &mut points {
        *i = coord_trm.dgtc2normal(i);
    }

    Some((points, mode))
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
                Some(&[
                    [-1, -1],
                    [half + 1, -1],
                    [half + 1, full + 1],
                    [-1, full + 1],
                ]),
                &[[0, 0], [half, full]],
                CurrentMode::AlongAxis,
            ),
            Some((vec![[0, 0], [0, 10], [10, 20]], CurrentMode::Diagonal)),
        );
        assert_eq!(
            render_by_minflip::<i64>(
                Some(&[
                    [-1, -1],
                    [half + 1, -1],
                    [half + 1, full + 1],
                    [-1, full + 1],
                ]),
                &[[0, 0], [half, full]],
                CurrentMode::Diagonal,
            ),
            Some((vec![[0, 0], [10, 10], [10, 20]], CurrentMode::AlongAxis)),
        );
    }
}
