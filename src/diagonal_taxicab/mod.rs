// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0
//! [Diagonal taxicab norm](https://fogti.codeberg.page/public-docs/Topology/diagonal-taxicab/diagonal-taxicab.pdf) for `n=2`.
//! and Diagonal taxicab rendering (deciding on a 45° embedding into the plane)

use alloc::vec::Vec;
use core::{
    cmp::Ordering,
    ops::{Add, Index, IndexMut, Mul, Neg, Not, Sub},
};

use i_triangle::i_overlay::{
    core::integer::OverlayInt,
    i_shape::int::{IntPoint, path::ContourExtension},
};
use numlike::{
    elem::{FnOne, FnZero},
    fns::Abs,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum CurrentMode {
    AlongAxis,
    Diagonal,
}

impl Not for CurrentMode {
    type Output = Self;
    fn not(self) -> Self {
        match self {
            Self::AlongAxis => Self::Diagonal,
            Self::Diagonal => Self::AlongAxis,
        }
    }
}

macro_rules! impl_index_by_curmode {
    ($ty:ident, $scalar:ident, $outty:tt) => {
        impl<$scalar> Index<CurrentMode> for $ty<$scalar> {
            type Output = $outty;

            #[inline]
            fn index(&self, index: CurrentMode) -> &Self::Output {
                match index {
                    CurrentMode::AlongAxis => &self.along_axis,
                    CurrentMode::Diagonal => &self.diagonal,
                }
            }
        }

        impl<$scalar> IndexMut<CurrentMode> for $ty<$scalar> {
            #[inline]
            fn index_mut(&mut self, index: CurrentMode) -> &mut Self::Output {
                match index {
                    CurrentMode::AlongAxis => &mut self.along_axis,
                    CurrentMode::Diagonal => &mut self.diagonal,
                }
            }
        }
    };
}

mod bresenham;
pub use bresenham::plot_line_by_bresenham;

mod dijkstra;
pub use dijkstra::*;

mod minflip;
pub use minflip::*;

mod norm;
pub use norm::Norm;

mod subdivide;
pub use subdivide::*;

#[derive(Clone, Debug, PartialEq)]
pub struct PolygonData<Scalar> {
    min_value: (Scalar, Scalar, bool),
    max_value: (Scalar, Scalar, bool),
    flip: bool,
    norm: Norm<Scalar>,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Directions<Scalar> {
    pub along_axis: [Scalar; 2],
    pub diagonal: [Scalar; 2],
}

impl_index_by_curmode!(Directions, Scalar, [Scalar; 2]);

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct DirectionMatrices<Scalar> {
    pub normal2dgtc: [[Scalar; 2]; 2],
    pub dgtc2normal: [[Scalar; 2]; 2],
}

impl<Scalar> Directions<Scalar>
where
    Scalar: Clone + Mul<Output = Scalar> + Sub<Output = Scalar> + Neg<Output = Scalar>,
{
    /// Calculates the matrices for the diagonal-taxicab coordinate transform where
    /// in the alternative coordiate system the relevant orignally-diagonal axis
    /// is orthogonal to the originally-along-axis axis.
    pub fn coord_transform_matrices(&self) -> DirectionMatrices<Scalar> {
        let dgtc2normal = [self.along_axis.clone(), self.diagonal.clone()];
        let mget = |a: u8, b: u8| dgtc2normal[a as usize][b as usize].clone();

        // determinant of dgtc2normal
        let det = mget(0, 0) * mget(1, 1) - mget(0, 1) * mget(1, 0);

        // MATH CORRECTNESS: note that `abs(det) = 1` and thus `(det)^(-1) = det`,
        //   one of the following summands is always zero,
        //   and the other one is either 1 or -1.
        //   Therefore it doesn't matter if we multiply or divide by `det`.
        let normal2dgtc = [
            [mget(1, 1), -mget(0, 1)].map(|i| i * det.clone()),
            [-mget(1, 0), mget(0, 0)].map(|i| i * det.clone()),
        ];

        DirectionMatrices {
            normal2dgtc,
            dgtc2normal,
        }
    }
}

impl<Scalar> DirectionMatrices<Scalar>
where
    Scalar: Clone + Add<Output = Scalar> + Mul<Output = Scalar>,
{
    /// Transform a coordinate from the euclidean coordinate system to the DGTC coordinate system
    pub fn normal2dgtc(&self, pt: &[Scalar; 2]) -> [Scalar; 2] {
        let mget = |a: &[Scalar; 2]| a[0].clone() * pt[0].clone() + a[1].clone() * pt[1].clone();
        [mget(&self.normal2dgtc[0]), mget(&self.normal2dgtc[1])]
    }

    /// Transform a coordinate from the DGTC coordinate system to the euclidean coordinate system
    pub fn dgtc2normal(&self, pt: &[Scalar; 2]) -> [Scalar; 2] {
        let mget = |a: &[Scalar; 2]| a[0].clone() * pt[0].clone() + a[1].clone() * pt[1].clone();
        [mget(&self.dgtc2normal[0]), mget(&self.dgtc2normal[1])]
    }

}

#[inline]
pub fn mode_to_dgtc_axis(mode: CurrentMode) -> u8 {
    match mode {
        CurrentMode::AlongAxis => 0,
        CurrentMode::Diagonal => 1,
    }
}

impl<Scalar> PolygonData<Scalar>
where
    Scalar: Clone
        + Abs<Output = Scalar>
        + FnZero
        + PartialOrd
        + Neg<Output = Scalar>
        + Sub<Output = Scalar>,
{
    pub fn new(x: [Scalar; 2]) -> Option<Self> {
        let [xa0, xa1] = x.map(|i| (i.clone(), i.clone().abs(), i.clone() != i.abs()));

        let (min_value, max_value, flip) = match xa0.1.partial_cmp(&xa1.1)? {
            Ordering::Less | Ordering::Equal => (xa0, xa1, false),
            Ordering::Greater => (xa1, xa0, true),
        };

        let norm = Norm {
            along_axis: max_value.1.clone() - min_value.1.clone(),
            diagonal: min_value.1.clone(),
        };

        Some(Self {
            min_value,
            max_value,
            flip,
            norm,
        })
    }

    /// Flips a vector aligned to `[|short-axis|, |long-axis|]` to the normal representation by
    /// reflecting it along the axes and the diagonal through [1, 1] as necessary.
    fn refl_from_canon_direction(&self, pt: &mut [Scalar; 2]) {
        {
            let mut neg_component = |comp: usize| {
                let new = -pt[comp].clone();
                pt[comp] = new;
            };

            if self.min_value.2 {
                neg_component(0);
            }
            if self.max_value.2 {
                neg_component(1);
            }
        }

        if self.flip {
            pt.reverse();
        }
    }

    #[inline]
    pub fn norm(&self) -> &Norm<Scalar> {
        &self.norm
    }

    pub fn polygon(&self) -> [[Scalar; 2]; 4] {
        let mut ret = [
            [Scalar::zero(), Scalar::zero()],
            [self.norm.diagonal.clone(), self.norm.diagonal.clone()],
            [self.norm.diagonal.clone(), self.max_value.1.clone()],
            [Scalar::zero(), self.norm.along_axis.clone()],
        ];
        for i in &mut ret[..] {
            self.refl_from_canon_direction(i);
        }
        ret
    }

    pub fn directions(&self) -> Directions<Scalar>
    where
        Scalar: FnOne,
    {
        let mut ret = Directions {
            along_axis: [Scalar::zero(), Scalar::one()],
            diagonal: [Scalar::one(), Scalar::one()],
        };
        self.refl_from_canon_direction(&mut ret.along_axis);
        self.refl_from_canon_direction(&mut ret.diagonal);
        ret
    }
}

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

#[cfg(test)]
mod tests {
    use super::*;

    impl<Scalar> DirectionMatrices<Scalar>
    where
        Scalar: Clone
            + core::fmt::Debug
            + PartialEq
            + Add<Output = Scalar>
            + Mul<Output = Scalar>
            + FnOne
            + FnZero,
    {
        fn validate(&self) {
            let mget = |a: usize, b: usize| {
                self.normal2dgtc[a][0].clone() * self.dgtc2normal[0][b].clone()
                    + self.normal2dgtc[a][1].clone() * self.dgtc2normal[1][b].clone()
            };
            assert_eq!(mget(0, 0), Scalar::one());
            assert_eq!(mget(0, 1), Scalar::zero());
            assert_eq!(mget(1, 0), Scalar::zero());
            assert_eq!(mget(1, 1), Scalar::one());

            let mget2 = |a: usize, b: usize| {
                self.normal2dgtc(&[
                    self.dgtc2normal[0][b].clone(),
                    self.dgtc2normal[1][b].clone(),
                ])[a]
                    .clone()
            };
            assert_eq!(mget2(0, 0), Scalar::one());
            assert_eq!(mget2(0, 1), Scalar::zero());
            assert_eq!(mget2(1, 0), Scalar::zero());
            assert_eq!(mget2(1, 1), Scalar::one());

            let mget_rev = |a: usize, b: usize| {
                self.dgtc2normal[a][0].clone() * self.normal2dgtc[0][b].clone()
                    + self.dgtc2normal[a][1].clone() * self.normal2dgtc[1][b].clone()
            };
            assert_eq!(mget_rev(0, 0), Scalar::one());
            assert_eq!(mget_rev(0, 1), Scalar::zero());
            assert_eq!(mget_rev(1, 0), Scalar::zero());
            assert_eq!(mget_rev(1, 1), Scalar::one());

            let mget2_rev = |a: usize, b: usize| {
                self.dgtc2normal(&[
                    self.normal2dgtc[0][b].clone(),
                    self.normal2dgtc[1][b].clone(),
                ])[a]
                    .clone()
            };
            assert_eq!(mget2_rev(0, 0), Scalar::one());
            assert_eq!(mget2_rev(0, 1), Scalar::zero());
            assert_eq!(mget2_rev(1, 0), Scalar::zero());
            assert_eq!(mget2_rev(1, 1), Scalar::one());
        }
    }

    /// Compute the diagonal-taxicab polygon corresponding to the line segment `x`
    fn polygon<Scalar>(x: [Scalar; 2]) -> Option<[[Scalar; 2]; 4]>
    where
        Scalar: Clone
            + Abs<Output = Scalar>
            + FnOne
            + FnZero
            + PartialOrd
            + Add<Output = Scalar>
            + Neg<Output = Scalar>
            + Sub<Output = Scalar>
            + Mul<Output = Scalar>,
        Scalar: core::fmt::Debug,
    {
        let tmp = PolygonData::new(x.clone())?;
        tmp.directions().coord_transform_matrices().validate();
        let ret = tmp.polygon();
        debug_assert_eq!(&ret[2], &x);
        Some(ret)
    }

    #[test]
    fn dt_polygon00() {
        let _ = polygon::<i32>([3, 5]).unwrap();
        let _ = polygon::<i32>([5, 3]).unwrap();

        let _ = polygon::<i32>([3, 10]).unwrap();
        let _ = polygon::<i32>([3, -10]).unwrap();
        let _ = polygon::<i32>([-3, 10]).unwrap();
        let _ = polygon::<i32>([-3, -10]).unwrap();

        let _ = polygon::<i32>([10, 3]).unwrap();
        let _ = polygon::<i32>([-10, 3]).unwrap();
        let _ = polygon::<i32>([10, -3]).unwrap();
        let _ = polygon::<i32>([-10, -3]).unwrap();
    }
}
