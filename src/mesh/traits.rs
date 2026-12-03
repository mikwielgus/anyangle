// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0

use numlike::types::Vector2;

pub trait Faced {
    type FaceId;
}

// TODO: these traits should actually be able to run fine in 3D as well, so they
// should be parametrized over the vector, not the scalar.

pub trait FaceContour<K>: Faced {
    fn face_contour(&self, face: &Self::FaceId) -> impl Iterator<Item = Vector2<K>> + '_;
}

pub trait FaceContourArray<K, const N: usize>: Faced {
    fn face_contour_array(&self, face: &Self::FaceId) -> &[Vector2<K>; N];
}

pub trait FaceCentroid<K>: Faced {
    fn face_centroid(&self, face: &Self::FaceId) -> Vector2<K>;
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

pub trait FacesSharedVerticesConstN<K, const N: usize>: Faced {
    fn faces_shared_vertices(
        &self,
        face1: &Self::FaceId,
        face2: &Self::FaceId,
    ) -> Option<[Vector2<K>; N]>;
}

pub trait Layered {
    type LayerId;
}
