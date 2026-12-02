// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0
//! Diagonal taxicab rendering (deciding on a 45° embedding into the plane)

use alloc::collections::{BinaryHeap, btree_map::Entry as BtmEntry};
use alloc::{vec, vec::Vec};
use core::iter;
use core::ops::{Add, AddAssign, Div};

use i_triangle::i_overlay::core::{
    integer::OverlayInt, overlay::ShapeType, relate::PredicateOverlay,
};
use i_triangle::i_overlay::i_shape::int::{IntPoint, path::ContourExtension};
use numlike::alg::ToringKit;
use numlike::elem::IsZero;
use numlike::fns::{Abs, Gcd, Pow};

use super::best_paths::{BestPaths, Entry};
use crate::math::diagonal_taxicab::*;

/// Check if a point is contained in the intersection of the listed simple polygons.
/// Assumes (but doesn't require) the polygons are distinct for efficiency reasons.
fn check_contained_in_all<Scalar>(
    point: &[Scalar; 2],
    intersection: &[Vec<IntPoint<Scalar>>],
) -> bool
where
    Scalar: OverlayInt,
{
    let point: IntPoint<Scalar> = point.clone().into();
    intersection
        .iter()
        .all(|polygon| polygon.contains_point(point))
}

pub fn penalty_dist_line_segment<Scalar, Amp>(
    line: &[[Scalar; 2]; 2],
    amplification: Amp,
) -> impl Fn(&[Scalar; 2]) -> Option<Scalar>
where
    Scalar: Abs<Output = Scalar> + Pow<Amp, Output = Scalar> + ToringKit,
    Amp: Clone,
{
    let line_normal = [
        line[0][1].clone() - line[1][1].clone(),
        line[1][0].clone() - line[0][0].clone(),
    ];
    let line_scalar =
        line[0][0].clone() * line_normal[0].clone() + line[0][1].clone() * line_normal[1].clone();
    move |pt| {
        Some(
            (pt[0].clone() * line_normal[0].clone() + pt[1].clone() * line_normal[1].clone()
                - line_scalar.clone())
            .abs()
            .pow(amplification.clone()),
        )
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SubdivideError<S, G> {
    /// Unable to compare the given coordinates
    /// ⇒ impossible to route,
    Incomparable,

    /// User-supplied `setup` function failed
    Setup(S),

    /// Unable to turn the GCD into an `usize`
    GcdIntoUsize(G),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SubdivideData<Scalar, T> {
    /// The endpoints of the input coincide
    /// ⇒ nothing to route
    SinglePoint([Scalar; 2]),

    /// The endpoints are already aligned to the 45° grid
    /// ⇒ nothing to route, direct connection works
    Aligned([[Scalar; 2]; 2]),

    /// All remaining cases
    Complex(T),
}

/// This function subdivides the given path along the points of the direct connections between
/// them where they exactly meet the grid, and calls the `inner` function for each part.
///
/// Each part is called on a segment with a norm that is equal along all calls,
/// so before invoking `inner` for each one, it calls `setup` such that one can do
/// precomputation of things that will be the same in each part,
/// e.g. compute a set of possibly shared renderings,
/// and each `inner` invocation just has to decide which one to use.
pub fn render_subdivide<Scalar, T, Es, R, MainR, Fs, Fi>(
    [start_point, end_point]: &[[Scalar; 2]; 2],
    setup: Fs,
    mut inner: Fi,
) -> Result<
    SubdivideData<Scalar, MainR>,
    SubdivideError<Es, <<Scalar as Gcd>::Output as TryInto<usize>>::Error>,
>
where
    Scalar: Abs<Output = Scalar> + Div<Output = Scalar> + AddAssign + Gcd + ToringKit,
    <Scalar as Gcd>::Output: Clone + Into<Scalar> + TryInto<usize>,
    Fs: FnOnce(&DiagonalTaxicabNorm<Scalar>) -> Result<T, Es>,
    Fi: FnMut(&T, &[[Scalar; 2]; 2]) -> R,
    MainR: iter::FromIterator<R>,
{
    use SubdivideData as Sdd;
    use SubdivideError as Sde;

    let [[pt_startx, pt_starty], [pt_endx, pt_endy]] = [start_point.clone(), end_point.clone()];
    let Some(dgtc_polygon_data) = DtPolygonData::new([pt_endx - pt_startx, pt_endy - pt_starty])
    else {
        return Err(Sde::Incomparable);
    };
    let norm = dgtc_polygon_data.norm();

    match (
        norm.along_axis.clone().is_zero(),
        norm.diagonal.clone().is_zero(),
    ) {
        (false, false) => {}
        (true, true) => return Ok(Sdd::SinglePoint(start_point.clone())),
        (true, false) | (false, true) => {
            return Ok(Sdd::Aligned([start_point.clone(), end_point.clone()]));
        }
    }

    let dgtc_directions = dgtc_polygon_data.directions();
    let gcd = norm.along_axis.clone().gcd(norm.diagonal.clone());
    let gcd_scalar: Scalar = gcd.clone().into();
    let gcd_usize: usize = gcd.clone().try_into().map_err(Sde::GcdIntoUsize)?;
    let norm_for_steps = DiagonalTaxicabNorm {
        along_axis: norm.along_axis.clone() / gcd_scalar.clone(),
        diagonal: norm.diagonal.clone() / gcd_scalar,
    };

    let ctx = match setup(&norm_for_steps) {
        Ok(ctx) => ctx,
        Err(e) => return Err(Sde::Setup(e)),
    };

    let mut points: Vec<[Scalar; 2]> = Vec::with_capacity(gcd_usize.checked_add(1).unwrap());
    {
        let offsets = [
            norm_for_steps.along_axis.clone() * dgtc_directions.along_axis[0].clone()
                + norm_for_steps.diagonal.clone() * dgtc_directions.diagonal[0].clone(),
            norm_for_steps.along_axis.clone() * dgtc_directions.along_axis[1].clone()
                + norm_for_steps.diagonal.clone() * dgtc_directions.diagonal[1].clone(),
        ];

        let mut last_point = start_point.clone();
        let mut norm = norm.clone();
        while !norm.clone().is_zero() {
            points.push(last_point.clone());
            norm = norm.clone() - norm_for_steps.clone();
            last_point[0] += offsets[0].clone();
            last_point[1] += offsets[1].clone();
        }
        points.push(last_point.clone());
    }

    Ok(Sdd::Complex(
        points
            .array_windows::<2>()
            .map(move |i| inner(&ctx, i))
            .collect(),
    ))
}

#[doc(hidden)]
/// This function attempts to render a 45° path such that it is closest to the
///
/// This function doesn't have a settled API yet and should be considered unstable.
///
/// ## Preconditions
/// * `poly_area` must be a convex polygon
/// * `endpoints` need to be contained in the polygon (excl. its boundary, inflate it if necessary)
pub fn render_direct_step<Scalar>(
    _poly_area: &[[Scalar; 2]],
    [start_point, end_point]: &[[Scalar; 2]; 2],
) -> Option<Vec<[Scalar; 2]>>
where
    Scalar:
        Abs<Output = Scalar> + Div<Output = Scalar> + Gcd<Output = Scalar> + ToringKit + OverlayInt,
{
    let [[pt_startx, pt_starty], [pt_endx, pt_endy]] = [start_point.clone(), end_point.clone()];
    let dgtc_polygon_data = DtPolygonData::new([pt_endx - pt_startx, pt_endy - pt_starty])?;
    let norm = dgtc_polygon_data.norm();

    match (norm.along_axis.is_zero(), norm.diagonal.is_zero()) {
        (false, false) => {}
        (true, true) => return Some(vec![start_point.clone()]),

        // only either along axis or diagonal, direct connection allowed
        (true, false) | (false, true) => return Some(vec![start_point.clone(), end_point.clone()]),
    }

    let dgtc_directions = dgtc_polygon_data.directions();
    // TODO: gcd limiting?
    let gcd = norm.along_axis.clone().gcd(norm.diagonal.clone());
    let norm_for_steps = DiagonalTaxicabNorm {
        along_axis: norm.along_axis.clone() / gcd.clone(),
        diagonal: norm.diagonal.clone() / gcd.clone(),
    };

    let mut ret = Vec::new();
    let mut last_point = start_point.clone();

    let mut norm = norm.clone();
    while !norm.along_axis.is_zero() && !norm.diagonal.is_zero() {
        ret.push(last_point);
        norm = norm.clone() - norm_for_steps.clone();
        last_point[0] += norm_for_steps.along_axis.clone() * dgtc_directions.along_axis[0].clone();
        last_point[1] += norm_for_steps.along_axis.clone() * dgtc_directions.along_axis[1].clone();
        ret.push(last_point);
        last_point[0] += norm_for_steps.diagonal.clone() * dgtc_directions.diagonal[0].clone();
        last_point[1] += norm_for_steps.diagonal.clone() * dgtc_directions.diagonal[1].clone();
    }

    ret.push(last_point.clone());
    if last_point != *end_point {
        // only either along axis or diagonal, direct connection allowed
        ret.push(end_point.clone());
    }

    // TODO: check that the result is contained in poly_area.

    Some(ret)
}

/// ## Preconditions
/// * `poly_area` must be a convex polygon
/// * `endpoints` need to be contained in the polygon (excl. its boundary, inflate it if necessary)
///
/// ## Other arguments
/// * `penalty` decides if a point is usable (otherwise, it returns `None`) and a score for it (lower is better)
pub fn render_step<Scalar, Score, PF>(
    poly_area: &[[Scalar; 2]],
    [start_point, end_point]: &[[Scalar; 2]; 2],
    penalty: PF,
) -> Option<Vec<[Scalar; 2]>>
where
    Scalar: Abs<Output = Scalar> + ToringKit + OverlayInt,
    Score: Add<Output = Score> + Clone + Default + Ord,
    PF: Fn(&[Scalar; 2]) -> Option<Score>,
{
    let mut heap = BinaryHeap::new();
    let mut best_paths = BestPaths::new();

    let [[pt_startx, pt_starty], [pt_endx, pt_endy]] = [start_point.clone(), end_point.clone()];
    let dgtc_polygon_data = DtPolygonData::new([pt_endx - pt_startx, pt_endy - pt_starty])?;

    heap.push(Entry {
        score: Score::default(),
        key: (start_point.clone(), dgtc_polygon_data.norm().clone()),
    });

    // TODO: use smallvec?
    let mut intersections = Vec::new();
    let poly_area: Vec<_> = poly_area.iter().map(|i| (*i).into()).collect();

    match (
        dgtc_polygon_data.norm().along_axis.is_zero(),
        dgtc_polygon_data.norm().diagonal.is_zero(),
    ) {
        (true, true) => return Some(vec![start_point.clone()]),
        (true, false) | (false, true) => intersections.push(poly_area),
        (false, false) => {
            let dgtc_polygon: Vec<_> = dgtc_polygon_data
                .polygon()
                .iter()
                .map(|i| [i[0] + pt_startx, i[1] + pt_starty].into())
                .collect();
            let mut overlay = PredicateOverlay::new(dgtc_polygon.len() + poly_area.len());
            overlay.add_contour(&poly_area, ShapeType::Clip);
            overlay.add_contour(&dgtc_polygon, ShapeType::Subject);

            if !overlay.intersects() {
                return None;
            }

            // check if subject is completely within clip
            if !overlay.within() {
                intersections.push(poly_area);
            }
            // handled separately via norm
            //intersections.push(dgtc_polygon);
        }
    }
    let intersections = intersections.into_boxed_slice();

    let dgtc_directions = dgtc_polygon_data.directions();

    // this is Dijkstra's algorithm
    // as getting faster to the endpoint is not a concern
    // given that that's definitionally equal in all cases
    // so the only thing that matters might be e.g. the distance to some set point as a bias
    while let Some(Entry {
        score: prev_score,
        key: (last_point, last_norm),
    }) = heap.pop()
    {
        if last_point == *end_point {
            assert_eq!(last_norm, Default::default());
            let path_so_far = best_paths.reconstruct_path(&last_point);
            return Some(path_so_far.into_iter().cloned().collect());
        }

        for (next_offset, delta_along_axis, delta_diagonal) in [
            (&dgtc_directions.along_axis, Scalar::one(), Scalar::zero()),
            (&dgtc_directions.diagonal, Scalar::zero(), Scalar::one()),
        ] {
            let cur_point = [
                last_point[0].clone() + next_offset[0].clone(),
                last_point[1].clone() + next_offset[1].clone(),
            ];

            if !check_contained_in_all(&cur_point, &intersections) {
                continue;
            }

            // TODO: checked_sub for DiagonalTaxicabNorm?
            if last_norm.along_axis < delta_along_axis || last_norm.diagonal < delta_diagonal {
                continue;
            }

            if let Some(score) = penalty(&cur_point) {
                // TODO: replace last point if it points into the same direction
                let new_full_score = prev_score.clone() + score;
                match best_paths.0.entry(cur_point.clone()) {
                    BtmEntry::Vacant(vac) => {
                        vac.insert(Entry {
                            score: (),
                            key: last_point.clone(),
                        });
                    }
                    BtmEntry::Occupied(_) => {
                        continue;
                    }
                }
                heap.push(Entry {
                    score: new_full_score,
                    key: (
                        cur_point,
                        last_norm
                            - DiagonalTaxicabNorm {
                                along_axis: delta_along_axis,
                                diagonal: delta_diagonal,
                            },
                    ),
                });
            }
        }
    }

    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unique() {
        assert_eq!(
            render_step::<i16, u16, _>(
                &[[-1, -1], [6, -1], [6, 1], [-1, 1]],
                &[[0, 0], [5, 0]],
                |_| Some(1),
            ),
            Some(vec![[0, 0], [1, 0], [2, 0], [3, 0], [4, 0], [5, 0]]),
        );
        assert_eq!(
            render_step::<i16, u16, _>(
                &[[1, 1], [-6, 1], [-6, -1], [1, -1]],
                &[[0, 0], [-5, 0]],
                |_| Some(1),
            ),
            Some(vec![[0, 0], [-1, 0], [-2, 0], [-3, 0], [-4, 0], [-5, 0]]),
        );
        assert_eq!(
            render_step::<i16, u16, _>(
                &[[-2, 0], [0, -2], [7, 5], [5, 7]],
                &[[0, 0], [5, 5]],
                |_| Some(1),
            ),
            Some(vec![[0, 0], [1, 1], [2, 2], [3, 3], [4, 4], [5, 5]]),
        );
        assert_eq!(
            render_step::<i16, u16, _>(
                &[[2, 0], [0, 2], [-7, -5], [-5, -7]],
                &[[0, 0], [-5, -5]],
                |_| Some(1),
            ),
            Some(vec![
                [0, 0],
                [-1, -1],
                [-2, -2],
                [-3, -3],
                [-4, -4],
                [-5, -5]
            ]),
        );
    }

    #[test]
    fn simple() {
        assert_eq!(
            render_step::<i16, u16, _>(
                &[[-1, -1], [6, -1], [6, 11], [-1, 11]],
                &[[0, 0], [5, 10]],
                |_| Some(1),
            ),
            Some(vec![
                [0, 0],
                [1, 1],
                [2, 2],
                [3, 3],
                [4, 4],
                [5, 5],
                [5, 6],
                [5, 7],
                [5, 8],
                [5, 9],
                [5, 10]
            ]),
        );
        assert_eq!(
            render_step::<i16, u16, _>(
                &[[1, 1], [-6, 1], [-6, -11], [1, -11]],
                &[[0, 0], [-5, -10]],
                |_| Some(1),
            ),
            Some(vec![
                [0, 0],
                [0, -1],
                [0, -2],
                [0, -3],
                [0, -4],
                [0, -5],
                [-1, -6],
                [-2, -7],
                [-3, -8],
                [-4, -9],
                [-5, -10]
            ]),
        );
    }

    #[test]
    fn large() {
        let half = 5000;
        let full = 10000;
        render_step::<i64, i64, _>(
            &[
                [-1, -1],
                [half + 1, -1],
                [half + 1, full + 1],
                [-1, full + 1],
            ],
            &[[0, 0], [half, full]],
            penalty_dist_line_segment(&[[0, 0], [half, full]], 2u16),
        )
        .unwrap();
    }

    #[test]
    fn direct_simple() {
        let half = 10;
        let full = 20;
        assert_eq!(
            render_direct_step::<i64>(
                &[
                    [-1, -1],
                    [half + 1, -1],
                    [half + 1, full + 1],
                    [-1, full + 1],
                ],
                &[[0, 0], [half, full]],
            ),
            Some(vec![
                [0, 0],
                [0, 1],
                [1, 2],
                [1, 3],
                [2, 4],
                [2, 5],
                [3, 6],
                [3, 7],
                [4, 8],
                [4, 9],
                [5, 10],
                [5, 11],
                [6, 12],
                [6, 13],
                [7, 14],
                [7, 15],
                [8, 16],
                [8, 17],
                [9, 18],
                [9, 19],
                [10, 20]
            ]),
        );
    }
}
