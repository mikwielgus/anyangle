// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0

use alloc::{collections::BTreeMap, vec, vec::Vec};
use core::cmp::Ordering;

pub struct BestPaths<S, T>(pub BTreeMap<T, Entry<S, T>>);

impl<S, T: Ord> BestPaths<S, T> {
    #[inline]
    pub fn new() -> Self {
        Self(BTreeMap::new())
    }

    pub fn reconstruct_path<'a>(&'a self, current: &'a T) -> Vec<&'a T> {
        let mut current = current;
        let mut ret = vec![current];
        while let Some(Entry { key, .. }) = self.0.get(current) {
            current = key;
            ret.push(key);
        }
        ret.reverse();
        ret
    }
}

impl<S, T: Ord> Default for BestPaths<S, T> {
    #[inline]
    fn default() -> Self {
        Self::new()
    }
}

/// An annotated node or other key, for ranking in a binary heap.
#[derive(Clone, Debug)]
pub struct Entry<S, K> {
    // end score = g_score + guessed_final_lower_score
    pub score: S,
    pub key: K,
}

impl<S: Ord, K: Ord> Ord for Entry<S, K> {
    fn cmp(&self, other: &Self) -> Ordering {
        // flip ordering on score
        S::cmp(&other.score, &self.score).then_with(|| self.key.cmp(&other.key))
    }
}

impl<S: Ord, K: Eq> Eq for Entry<S, K> {}

impl<S: Ord, K: Ord> PartialOrd for Entry<S, K> {
    #[inline]
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl<S: Ord, K: PartialEq> PartialEq for Entry<S, K> {
    fn eq(&self, other: &Self) -> bool {
        S::cmp(&self.score, &other.score) == Ordering::Equal && self.key == other.key
    }
    #[allow(clippy::partialeq_ne_impl)]
    fn ne(&self, other: &Self) -> bool {
        S::cmp(&self.score, &other.score) != Ordering::Equal || self.key != other.key
    }
}
