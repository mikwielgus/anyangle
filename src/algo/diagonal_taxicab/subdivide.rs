// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0
//! Diagonal taxicab rendering via subdivision

use alloc::{vec, vec::Vec};
use core::iter;
use core::ops::{AddAssign, Div};

use i_triangle::i_overlay::core::integer::OverlayInt;
use numlike::alg::ToringKit;
use numlike::elem::IsZero;
use numlike::fns::{Abs, Gcd};

use crate::math::diagonal_taxicab::*;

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
    Fs: FnOnce(&PolygonData<Scalar>, &Norm<Scalar>) -> Result<T, Es>,
    Fi: FnMut(&T, &[[Scalar; 2]; 2]) -> R,
    MainR: iter::FromIterator<R>,
{
    use SubdivideData as Sdd;
    use SubdivideError as Sde;

    let [[pt_startx, pt_starty], [pt_endx, pt_endy]] = [start_point.clone(), end_point.clone()];
    let Some(dgtc_polygon_data) = PolygonData::new([pt_endx - pt_startx, pt_endy - pt_starty])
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
    let norm_for_steps = Norm {
        along_axis: norm.along_axis.clone() / gcd_scalar.clone(),
        diagonal: norm.diagonal.clone() / gcd_scalar,
    };

    let ctx = setup(&dgtc_polygon_data, &norm_for_steps).map_err(Sde::Setup)?;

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
    endpoints: &[[Scalar; 2]; 2],
) -> Option<Vec<[Scalar; 2]>>
where
    Scalar: Abs<Output = Scalar>
        + Div<Output = Scalar>
        + Gcd<Output = Scalar>
        + ToringKit
        + OverlayInt
        + TryInto<usize>,
{
    // TODO: check that the result is contained in poly_area.

    Some(
        match render_subdivide::<_, _, core::convert::Infallible, [[Scalar; 2]; 2], Vec<_>, _, _>(
            endpoints,
            |dgtc_poly_data, norm_for_steps| Ok((dgtc_poly_data.directions(), *norm_for_steps)),
            |(dgtc_directions, norm_for_steps), [step_point, _]| {
                [*step_point, {
                    let mut last_point = *step_point;
                    last_point[0] += norm_for_steps.along_axis * dgtc_directions.along_axis[0];
                    last_point[1] += norm_for_steps.along_axis * dgtc_directions.along_axis[1];
                    last_point
                }]
            },
        )
        .ok()?
        {
            SubdivideData::SinglePoint(pt) => vec![pt],
            SubdivideData::Aligned(pts) => pts.to_vec(),
            SubdivideData::Complex(cplx) => cplx
                .into_iter()
                .flat_map(|i: [[Scalar; 2]; 2]| i.into_iter())
                .chain(core::iter::once(endpoints[1]))
                .collect::<Vec<[Scalar; 2]>>(),
        },
    )
}

#[cfg(test)]
mod tests {
    use super::*;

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
