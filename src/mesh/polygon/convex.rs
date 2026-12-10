// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0

use alloc::vec::Vec;

use i_triangle::i_overlay::core::integer::OverlayInt;
use i_triangle::i_overlay::i_float::int::number::int::IntNumber;
use i_triangle::i_overlay::i_float::int::point::IntPoint;
use i_triangle::i_overlay::i_shape::int::shape::IntShapes;
use i_triangle::int::triangulatable::IntTriangulatable;
use nonany::NonMaxUsize;
use numlike::alg::FieldKit;
use numlike::convert::CastInto;
use numlike::types::Vector2;

use crate::mesh::traits::{FaceCentroid, FaceContour, Faced, NodePosition, Noded};

#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub struct ConvexPolygonId(NonMaxUsize);

impl ConvexPolygonId {
    pub fn new(index: usize) -> Self {
        Self(NonMaxUsize::new(index).expect("index is MAX, which is forbidden"))
    }

    pub fn index(&self) -> usize {
        self.0.get()
    }
}

#[derive(Clone, Debug, Default)]
pub struct ConvexPolygonization<K> {
    polygons: Vec<Vec<Vector2<K>>>,
}

impl<K> ConvexPolygonization<K> {
    pub fn polygons(&self) -> &[Vec<Vector2<K>>] {
        &self.polygons
    }
}

impl<K> ConvexPolygonization<K>
where
    K: Clone + IntNumber + OverlayInt,
{
    pub fn new(polygons_with_holes: Vec<Vec<Vec<Vector2<K>>>>) -> Self {
        let i_triangle_polygons_with_holes: IntShapes<K> =
            Self::polygons_with_holes_to_i_triangle_shapes(polygons_with_holes);

        let i_triangle_convex_polygons = i_triangle_polygons_with_holes
            .triangulate()
            .into_delaunay()
            .to_convex_polygons();
        let polygons = Self::i_triangle_convex_polygons_to_polygons(i_triangle_convex_polygons);

        Self { polygons }
    }

    fn polygons_with_holes_to_i_triangle_shapes(
        polygons_with_holes: Vec<Vec<Vec<Vector2<K>>>>,
    ) -> IntShapes<K> {
        polygons_with_holes
            .into_iter()
            .map(|shape| {
                shape
                    .into_iter()
                    .map(|contour| {
                        contour
                            .into_iter()
                            .map(|p| IntPoint::new(p.x, p.y))
                            .collect()
                    })
                    .collect()
            })
            .collect()
    }

    fn i_triangle_convex_polygons_to_polygons(
        i_triangle_convex_polygons: Vec<Vec<IntPoint<K>>>,
    ) -> Vec<Vec<Vector2<K>>> {
        i_triangle_convex_polygons
            .into_iter()
            .map(|polygon| {
                polygon
                    .into_iter()
                    .map(|v| Vector2 { x: v.x, y: v.y })
                    .collect()
            })
            .collect()
    }
}

impl<K> Noded for ConvexPolygonization<K> {
    type NodeId = ConvexPolygonId;
}

impl<K: FieldKit> NodePosition for ConvexPolygonization<K>
where
    usize: CastInto<K>,
{
    type Position = Vector2<K>;

    fn node_position(&self, node: &ConvexPolygonId) -> Vector2<K> {
        self.face_centroid(node)
    }
}

impl<K> Faced for ConvexPolygonization<K> {
    type FaceId = ConvexPolygonId;
}

impl<K: Clone> FaceContour<Vector2<K>> for ConvexPolygonization<K> {
    fn face_contour(&self, face: &ConvexPolygonId) -> impl Iterator<Item = Vector2<K>> + '_ {
        self.polygons[face.index()].iter().cloned()
    }
}

impl<K: FieldKit> FaceCentroid<Vector2<K>> for ConvexPolygonization<K>
where
    usize: CastInto<K>,
{
    fn face_centroid(&self, face: &Self::FaceId) -> Vector2<K> {
        let polygon = &self.polygons[face.index()];

        polygon.iter().cloned().fold(
            Vector2 {
                x: K::zero(),
                y: K::zero(),
            },
            |acc, vertex| acc + vertex,
        ) / polygon.len().cast_into()
    }
}
