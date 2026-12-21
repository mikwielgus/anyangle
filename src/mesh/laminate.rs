// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0

use alloc::vec::Vec;

use numlike::alg::FieldKit;
use numlike::convert::CastFrom;
use numlike::elem::{FnOne, FnZero};
use numlike::types::Vector2;
use polygon_unionfind::{BoolOps, Contours, Inflate, Laminate, PolygonId, Scalar};

use crate::mesh::traits::{EdgeCost, NodeNeighbors, NodePosition, Noded};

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

impl<K: Scalar + Ord, P: BoolOps<P> + Clone + Contours<K> + Inflate<K>> NodeNeighbors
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

impl<K: CastFrom<usize> + Scalar + FieldKit, P: BoolOps<P> + Clone + Contours<K> + Inflate<K>>
    NodePosition for Laminate<K, P>
{
    type Position = Vector2<K>;

    fn node_position(&self, node: &LaminateNodeId) -> Vector2<K> {
        // Centroid calculation from polygon boundaries.
        //
        // TODO: Instead just assume all search graph edges have unit cost.
        //
        // Centroid is not a good solution here because the centroid is not
        // guaranteed to be inside the polygon. Pole of inaccesibility could
        // work, but is more expensive to calculate and is not guaranteed to be
        // easily visible.

        let polygon = match node {
            LaminateNodeId::LaminaPolygon(PolygonOnLayerId { lamina, polygon }) => self.laminas()
                // XXX: This is sooo long. Would be good to shorten this somehow.
                [*lamina]
                .main()
                .sidings()
                .last()
                .expect("no lamina sidings")
                .minuend()
                .polygons()
                .get(polygon.index())
                .expect("lamina polygon not found under given index"),
            LaminateNodeId::Interpolygon(PolygonOnLayerId { lamina, polygon }) => self
                .interlaminas()[*lamina]
                .main()
                .polygons()
                .get(polygon.index())
                .expect("interlamina polygon not found under given index"),
        };
        let vertex_count = CastFrom::cast_from(polygon.exterior().len());

        polygon
            .exterior()
            .iter()
            .fold(Vector2::zero(), |acc, vertex| acc + vertex.clone())
            / vertex_count
    }
}

impl<K: FnOne, P, L, T> EdgeCost<K> for Laminate<K, P, L, T> {
    fn edge_cost(&self, _node1: &Self::NodeId, _node2: &Self::NodeId) -> K {
        <K as FnOne>::one()
    }
}
