// SPDX-FileCopyrightText: 2027 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0
//! A tracker for active line segments in scan-line algorithms
//! implemented via a directed graph pointing in both directions of travel

use alloc::{
    collections::BTreeSet,
    vec::{IntoIter as VecIntoIter, Vec},
};
use core::{
    iter::{Peekable, from_fn},
    ops::RangeBounds,
};

#[derive(Clone, Debug)]
pub struct MinFacer<P, Fe> {
    /// currently + later active points / line segments
    points: Peekable<VecIntoIter<(P, P)>>,

    /// currently active line segments
    active: BTreeSet<(P, P)>,

    /// extraction function `Fe: &P -> S`
    extract: Fe,
}

impl<S, P, Fe> MinFacer<P, Fe>
where
    S: Ord,
    P: Clone + Ord,
    Fe: Fn(&P) -> S,
{
    pub fn new(extract: Fe, line_segments: impl Iterator<Item = (P, P)>) -> Self {
        let mut points = Vec::new();

        for (a, b) in line_segments {
            // This check is necessary to not mess up the deduplication and invariants
            if a != b {
                points.push((a.clone(), b.clone()));
                points.push((b, a));
            }
        }

        points.sort_by_key(|ev| (extract(&ev.0), extract(&ev.1), ev.clone()));
        points.dedup();
        points.shrink_to_fit();

        Self {
            points: points.into_iter().peekable(),
            active: BTreeSet::new(),
            extract,
        }
    }

    pub fn advance<'a>(
        &'a mut self,
        rn: impl RangeBounds<S> + 'a,
    ) -> impl Iterator<Item = (P, P)> + 'a {
        let points = &mut self.points;
        let extract = &self.extract;
        let active = &mut self.active;
        from_fn(move || {
            let event = points.peek()?;
            if !rn.contains(&extract(&event.0)) {
                return None;
            }
            points.next()
        })
        .inspect(move |event| {
            if !active.remove(&(event.1.clone(), event.0.clone())) {
                active.insert(event.clone());
            }
        })
    }

    #[inline]
    pub fn active(&self) -> &BTreeSet<(P, P)> {
        &self.active
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test00() {
        use alloc::vec;

        let mut mf = MinFacer::new(
            |[a, _]| *a,
            [
                ([0, 0], [1, 1]),
                ([0, 0], [1, -1]),
                ([1, -1], [2, 0]),
                ([1, 1], [2, 0]),
            ]
            .into_iter(),
        );

        assert_eq!(
            mf.advance(..=1).collect::<Vec<_>>(),
            [
                ([0, 0], [1, -1]),
                ([0, 0], [1, 1]),
                ([1, -1], [0, 0]),
                ([1, 1], [0, 0]),
                ([1, -1], [2, 0]),
                ([1, 1], [2, 0]),
            ]
        );
        assert_eq!(
            mf.active(),
            &vec![([1, -1], [2, 0]), ([1, 1], [2, 0])]
                .into_iter()
                .collect()
        );

        assert_eq!(
            mf.advance(..=2).collect::<Vec<_>>(),
            [([2, 0], [1, -1]), ([2, 0], [1, 1])]
        );
        assert_eq!(mf.active(), &vec![].into_iter().collect());
    }
}
