// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0

use alloc::vec::Vec;

pub trait Noded {
    type NodeId;
}

pub trait NodeNeighbors: Noded {
    fn node_neighbors(&self, node: &Self::NodeId) -> impl Iterator<Item = Self::NodeId> + '_;
}

pub trait NodePosition: Noded {
    type Position;

    fn node_position(&self, node: &Self::NodeId) -> Self::Position;
}

pub trait EdgeCost<K>: Noded {
    fn edge_cost(&self, node1: &Self::NodeId, node2: &Self::NodeId) -> K;
}

pub trait Faced {
    type FaceId;
}

// TODO: these traits should actually be able to run fine in 3D as well, so they
// should be parametrized over the vector, not the scalar.

pub trait FaceContour<V>: Faced {
    fn face_contour(&self, face: &Self::FaceId) -> impl Iterator<Item = V> + '_;
}

pub trait FaceContourArray<V, const N: usize>: Faced {
    fn face_contour_array(&self, face: &Self::FaceId) -> &[V; N];
}

pub trait FaceCentroid<V>: Faced {
    fn face_centroid(&self, face: &Self::FaceId) -> V;
}

pub trait FaceAdjacents: Faced {
    fn face_adjacents(&self, face: &Self::FaceId) -> impl Iterator<Item = Self::FaceId> + '_;
}

pub trait FaceAdjacentsArray<const N: usize>: Faced {
    fn face_adjacents_array(&self, face: &Self::FaceId) -> &[Self::FaceId; N];
}

pub trait FaceAdjacentsArrayOfOptions<const N: usize>: Faced {
    fn face_adjacents_array_of_options(&self, face: &Self::FaceId) -> &[Option<Self::FaceId>; N];
}

pub trait FacesSharedVerticesConstN<V, const N: usize>: Faced {
    fn faces_shared_vertices(&self, face1: &Self::FaceId, face2: &Self::FaceId) -> Option<[V; N]>;
}

pub trait Layered {
    type LayerId;
}

pub trait GraphPathfinder<G: Noded> {
    type Cost;

    fn new(graph: &G, start: G::NodeId, goal: G::NodeId) -> Self;
    fn find_path_filtered(
        &mut self,
        graph: &G,
        filter: impl Fn(&G::NodeId, &G::NodeId) -> bool,
    ) -> Option<Vec<G::NodeId>>;
    fn path_cost(graph: &G, path: &[G::NodeId]) -> Self::Cost;
}
