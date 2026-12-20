// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0

use alloc::vec::Vec;

use polygon_unionfind::{BoolOps, Contours, Inflate, Laminate, PolygonId, Scalar};

use crate::mesh::traits::{NodeNeighbors, Noded};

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

impl<K: Scalar + Ord, P: Clone + Contours<K> + Inflate<K> + BoolOps<P>> NodeNeighbors
    for Laminate<K, P>
{
    fn node_neighbors(&self, node: &LaminateNodeId) -> impl Iterator<Item = LaminateNodeId> + '_ {
        match node {
            LaminateNodeId::LaminaPolygon(PolygonOnLayerId { lamina, polygon }) => {
                let mut neighbors = Vec::new();

                neighbors.extend(self.interpolygons_above(*lamina, *polygon).into_iter().map(
                    |above_polygon| {
                        LaminateNodeId::Interpolygon(PolygonOnLayerId {
                            lamina: lamina.saturating_sub(1),
                            polygon: above_polygon,
                        })
                    },
                ));
                neighbors.extend(self.interpolygons_below(*lamina, *polygon).into_iter().map(
                    |below_polygon| {
                        LaminateNodeId::Interpolygon(PolygonOnLayerId {
                            lamina: *lamina,
                            polygon: below_polygon,
                        })
                    },
                ));

                neighbors.into_iter()
            }
            LaminateNodeId::Interpolygon(PolygonOnLayerId { lamina, polygon }) => {
                let mut neighbors = Vec::new();

                neighbors.extend(self.polygons_above(*lamina, *polygon).into_iter().map(
                    |above_polygon| {
                        LaminateNodeId::LaminaPolygon(PolygonOnLayerId {
                            lamina: *lamina,
                            polygon: above_polygon,
                        })
                    },
                ));
                neighbors.extend(self.polygons_below(*lamina, *polygon).into_iter().map(
                    |below_polygon| {
                        LaminateNodeId::LaminaPolygon(PolygonOnLayerId {
                            lamina: lamina.saturating_add(1),
                            polygon: below_polygon,
                        })
                    },
                ));

                neighbors.into_iter()
            }
        }
    }
}
