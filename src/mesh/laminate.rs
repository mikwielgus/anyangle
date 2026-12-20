// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0

use polygon_unionfind::{Laminate, PolygonId};

use crate::mesh::traits::Noded;

#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub struct PolygonOnLayerId {
    lamina: usize,
    polygon: PolygonId,
}

#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum LaminateNodeId {
    LaminaPolygon(PolygonOnLayerId),
    Interpolygon(PolygonOnLayerId),
}

impl<K, P, L, T> Noded for Laminate<K, P, L, T> {
    type NodeId = LaminateNodeId;
}
