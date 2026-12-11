// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0
//! [Diagonal taxicab norm](https://fogti.codeberg.page/public-docs/Topology/diagonal-taxicab/diagonal-taxicab.pdf) for `n=2`.

use approx::AbsDiffEq;
use core::{
    cmp::Ordering,
    ops::{Add, AddAssign, Index, IndexMut, Mul, Neg, Not, Sub, SubAssign},
};
use numlike::elem::{AssocConstZero, FnOne, FnZero, IsZero};
use numlike::fns::Abs;

mod bresenham;
pub use bresenham::plot_line_by_bresenham;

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

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Norm<Scalar> {
    pub along_axis: Scalar,
    pub diagonal: Scalar,
}

impl_index_by_curmode!(Norm, Scalar, Scalar);

impl<Scalar> Norm<Scalar>
where
    Scalar: Clone + Abs<Output = Scalar> + PartialOrd + Sub<Output = Scalar>,
{
    pub fn new(x: [Scalar; 2]) -> Option<Self> {
        let [x0, x1] = x.map(Abs::abs);

        let (min_value, max_value) = match x0.partial_cmp(&x1)? {
            Ordering::Less | Ordering::Equal => (x0, x1),
            Ordering::Greater => (x1, x0),
        };

        Some(Self {
            along_axis: max_value - min_value.clone(),
            diagonal: min_value,
        })
    }

    #[inline]
    pub fn unit_towards(mode: CurrentMode) -> Self
    where
        Scalar: Default + FnOne,
    {
        let mut this = Self::default();
        this[mode] = Scalar::one();
        this
    }
}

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

// re: mul_add, see https://github.com/rust-lang/rust/issues/137578

impl<Scalar> From<Norm<Scalar>> for f32
where
    Scalar: Into<Self>,
{
    fn from(x: Norm<Scalar>) -> Self {
        // core::f32::consts::SQRT_2.mul_add(x.diagonal.into(), x.along_axis.into())
        core::f32::consts::SQRT_2 * x.diagonal.into() + x.along_axis.into()
    }
}

impl<Scalar> From<Norm<Scalar>> for f64
where
    Scalar: Into<Self>,
{
    fn from(x: Norm<Scalar>) -> Self {
        // core::f64::consts::SQRT_2.mul_add(x.diagonal.into(), x.along_axis.into())
        core::f64::consts::SQRT_2 * x.diagonal.into() + x.along_axis.into()
    }
}

impl<Scalar: Add<Output = Scalar>> Add for Norm<Scalar> {
    type Output = Self;

    fn add(self, rhs: Self) -> Self {
        Self {
            along_axis: self.along_axis + rhs.along_axis,
            diagonal: self.diagonal + rhs.diagonal,
        }
    }
}

impl<Scalar: Sub<Output = Scalar>> Sub for Norm<Scalar> {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self {
        Self {
            along_axis: self.along_axis - rhs.along_axis,
            diagonal: self.diagonal - rhs.diagonal,
        }
    }
}

impl<Scalar: AddAssign> AddAssign for Norm<Scalar> {
    fn add_assign(&mut self, rhs: Self) {
        self.along_axis += rhs.along_axis;
        self.diagonal += rhs.diagonal;
    }
}

impl<Scalar: SubAssign> SubAssign for Norm<Scalar> {
    fn sub_assign(&mut self, rhs: Self) {
        self.along_axis -= rhs.along_axis;
        self.diagonal -= rhs.diagonal;
    }
}

impl<Scalar> PartialOrd for Norm<Scalar>
where
    Scalar: Clone + Ord + Add<Output = Scalar> + Mul<Output = Scalar> + Sub<Output = Scalar>,
{
    #[inline]
    fn partial_cmp(&self, oth: &Self) -> Option<Ordering> {
        Some(self.cmp(oth))
    }
}

impl<Scalar> Ord for Norm<Scalar>
where
    Scalar: Clone + Ord + Add<Output = Scalar> + Mul<Output = Scalar> + Sub<Output = Scalar>,
{
    fn cmp(&self, oth: &Self) -> Ordering {
        match (
            self.along_axis.cmp(&oth.along_axis),
            self.diagonal.cmp(&oth.diagonal),
        ) {
            (Ordering::Equal, x) | (x, Ordering::Equal) => x,
            (x, y) if x == y => x,
            (x, y) => {
                let aa = self.along_axis.clone() - oth.along_axis.clone();
                let dd = self.diagonal.clone() - oth.diagonal.clone();
                let aa_sq = aa.clone() * aa;
                let dg_sq = dd.clone() * dd;
                let dg_sq = dg_sq.clone() + dg_sq;
                if aa_sq >= dg_sq { x } else { y }
            }
        }
    }
}

impl<Scalar> AbsDiffEq for Norm<Scalar>
where
    Scalar: AbsDiffEq,
    Scalar::Epsilon: Clone,
{
    type Epsilon = Scalar::Epsilon;

    #[inline]
    fn default_epsilon() -> Self::Epsilon {
        Scalar::default_epsilon()
    }

    fn abs_diff_eq(&self, other: &Self, epsilon: Self::Epsilon) -> bool {
        Scalar::abs_diff_eq(&self.along_axis, &other.along_axis, epsilon.clone())
            && Scalar::abs_diff_eq(&self.diagonal, &other.diagonal, epsilon)
    }
}

impl<Scalar: FnZero> FnZero for Norm<Scalar> {
    fn zero() -> Self {
        Self {
            along_axis: Scalar::zero(),
            diagonal: Scalar::zero(),
        }
    }
}

impl<Scalar: AssocConstZero<Value = Scalar>> AssocConstZero for Norm<Scalar> {
    type Value = Self;

    const ZERO: Self = Self {
        along_axis: Scalar::ZERO,
        diagonal: Scalar::ZERO,
    };
}

impl<Scalar: IsZero> IsZero for Norm<Scalar> {
    #[inline]
    fn is_zero(self) -> bool {
        self.along_axis.is_zero() && self.diagonal.is_zero()
    }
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
    fn norm_f64() {
        use approx::AbsDiffEq;
        assert!(
            f64::from(Norm::<f64>::new([8., 8.]).unwrap())
                .abs_diff_eq(&11.313708498984761, f64::EPSILON),
        );
        assert!(
            f64::from(Norm::<f64>::new([8., 10.343]).unwrap())
                .abs_diff_eq(&13.656708498984761, f64::EPSILON),
        );
        assert!(f64::from(Norm::<f64>::new([0., 16.]).unwrap()).abs_diff_eq(&16., f64::EPSILON),);
    }

    #[test]
    fn norm_i32() {
        assert_eq!(
            Norm::<i32>::new([8, 8]),
            Some(Norm {
                along_axis: 0,
                diagonal: 8,
            })
        );
        assert_eq!(
            Norm::<i32>::new([8, 10]),
            Some(Norm {
                along_axis: 2,
                diagonal: 8,
            })
        );
        assert!(
            Norm {
                along_axis: 0,
                diagonal: 8,
            } < Norm {
                along_axis: 2,
                diagonal: 8,
            }
        );
        assert_eq!(
            Norm::<i32>::new([10, 8]),
            Some(Norm {
                along_axis: 2,
                diagonal: 8,
            })
        );
        assert_eq!(
            Norm::<i32>::new([0, 16]),
            Some(Norm {
                along_axis: 16,
                diagonal: 0,
            })
        );
        assert!(
            Norm {
                along_axis: 2,
                diagonal: 8,
            } < Norm {
                along_axis: 16,
                diagonal: 0,
            }
        )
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
