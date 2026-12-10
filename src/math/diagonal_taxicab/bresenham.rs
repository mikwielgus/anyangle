// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0
//
// Reference / bibliography:
//   Jack E. Bresenham, Algorithm for Computer Control of a Digital Plotter, IBM Systems Journal, 4(1):25-30, 1965.
//   Reprinted in Interactive Computer Graphics, Herbert Freeman ed., 1980, and Seminal Graphics:
//   Pioneering Efforts That Shaped The Field, Rosalee Wolfe ed., ACM SIGGRAPH, 1998.
//
//! An implementation of [Bresenham's algorithm](https://en.wikipedia.org/wiki/Bresenham%27s_line_algorithm#All_cases)

// NOTE: unfortunately, core::iter::Step is still unstable.

use alloc::vec::Vec;
use core::{fmt, ops};

use numlike::{alg::ToringKit, fns::Abs};

use super::CurrentMode;

fn plot_line_low<Scalar>(x0: Scalar, y0: Scalar, x1: Scalar, y1: Scalar) -> Vec<[Scalar; 2]>
where
    Scalar: ToringKit + TryInto<isize> + ops::AddAssign,
    <Scalar as TryInto<isize>>::Error: fmt::Debug,
    isize: TryInto<Scalar>,
    <isize as TryInto<Scalar>>::Error: fmt::Debug,
{
    let dx = x1.clone() - x0.clone();
    let mut dy = y1.clone() - y0.clone();
    let mut yi = Scalar::one();

    if dy < Scalar::zero() {
        yi = -Scalar::one();
        dy = -dy;
    }
    let (dy, yi) = (dy, yi);

    let two = Scalar::one() + Scalar::one();
    let mut d = two.clone() * dy.clone() - dx.clone();
    let dydx = dy.clone() - dx.clone();
    let mut y = y0;

    let mut ret = Vec::new();
    ret.push([x0.clone(), y.clone()]);
    let mut mode = None;
    for x in x0.try_into().unwrap()..=x1.clone().try_into().unwrap() {
        let x: Scalar = x.try_into().unwrap();
        let old_mode = mode;
        let pt = [x.clone(), y.clone()];
        let new_mode = if d > Scalar::zero() {
            y += yi.clone();
            d += two.clone() * dydx.clone();
            CurrentMode::Diagonal
        } else {
            d += two.clone() * dy.clone();
            CurrentMode::AlongAxis
        };
        mode = Some(new_mode);

        if let Some(old_mode) = old_mode {
            if old_mode != new_mode || x == x1 {
                ret.push(pt);
            }
        }
    }
    ret
}

fn plot_line_high<Scalar>(x0: Scalar, y0: Scalar, x1: Scalar, y1: Scalar) -> Vec<[Scalar; 2]>
where
    Scalar: ToringKit + TryInto<isize> + ops::AddAssign,
    <Scalar as TryInto<isize>>::Error: fmt::Debug,
    isize: TryInto<Scalar>,
    <isize as TryInto<Scalar>>::Error: fmt::Debug,
{
    // swap x and y coordinates
    let mut ret = plot_line_low(y0, x0, y1, x1);
    for pt in &mut ret {
        pt.reverse();
    }
    ret
}

pub fn plot_line_by_bresenham<Scalar>(
    x0: Scalar,
    y0: Scalar,
    x1: Scalar,
    y1: Scalar,
) -> Vec<[Scalar; 2]>
where
    Scalar: Abs<Output = Scalar> + ToringKit + TryInto<isize> + ops::AddAssign,
    <Scalar as TryInto<isize>>::Error: fmt::Debug,
    isize: TryInto<Scalar>,
    <isize as TryInto<Scalar>>::Error: fmt::Debug,
{
    let dx = x1.clone() - x0.clone();
    let dy = y1.clone() - y0.clone();

    if dy.abs() < dx.abs() {
        if x0 > x1 {
            plot_line_low(x1, y1, x0, y0)
        } else {
            plot_line_low(x0, y0, x1, y1)
        }
    } else {
        if y0 > y1 {
            plot_line_high(x1, y1, x0, y0)
        } else {
            plot_line_high(x0, y0, x1, y1)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::plot_line_by_bresenham as plbbh;
    use alloc::vec;

    #[test]
    fn simple00() {
        assert_eq!(
            plbbh::<i8>(0, 0, 5, 10),
            vec![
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
                [5, 10]
            ]
        );
    }

    #[test]
    fn simple00long() {
        assert_eq!(
            plbbh::<i8>(0, 0, 5, 20),
            vec![
                [0, 0],
                [0, 2],
                [1, 3],
                [1, 6],
                [2, 7],
                [2, 10],
                [3, 11],
                [3, 14],
                [4, 15],
                [4, 18],
                [5, 19],
                [5, 20]
            ]
        );
    }

    #[test]
    fn simple01() {
        assert_eq!(
            plbbh::<i8>(0, 0, -5, 10),
            vec![
                [0, 0],
                [0, 1],
                [-1, 2],
                [-1, 3],
                [-2, 4],
                [-2, 5],
                [-3, 6],
                [-3, 7],
                [-4, 8],
                [-4, 9],
                [-5, 10]
            ]
        );
    }

    #[test]
    fn simple02() {
        assert_eq!(
            plbbh::<i8>(0, 0, 5, -10),
            vec![
                [5, -10],
                [5, -9],
                [4, -8],
                [4, -7],
                [3, -6],
                [3, -5],
                [2, -4],
                [2, -3],
                [1, -2],
                [1, -1],
                [0, 0]
            ]
        );
    }

    #[test]
    fn simple04() {
        assert_eq!(
            plbbh::<i8>(0, 0, -5, -10),
            vec![
                [-5, -10],
                [-5, -9],
                [-4, -8],
                [-4, -7],
                [-3, -6],
                [-3, -5],
                [-2, -4],
                [-2, -3],
                [-1, -2],
                [-1, -1],
                [0, 0]
            ]
        );
    }
}
