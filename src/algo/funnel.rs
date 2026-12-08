// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0
//! An implementation of the [simple stupid funnel
//! algorithm](https://digestingduck.blogspot.com/2010/03/simple-stupid-funnel-algorithm.html).

use alloc::vec::Vec;
use core::ops::ControlFlow;

use numlike::alg::PoringKit;
use numlike::types::Vector2;

use crate::mesh::traits::{FaceContourArray, FacesSharedVerticesConstN};

pub struct PortalFunnel<K> {
    pub portals: Vec<[Vector2<K>; 2]>,
    pub apex: Vector2<K>,
    pub left: Vector2<K>,
    pub right: Vector2<K>,
    pub path: Vec<Vector2<K>>,
    pub curr_portal_index: usize,
    pub left_index: usize,
    pub right_index: usize,
}

impl<K: PoringKit> PortalFunnel<K> {
    pub fn new(mut portals: Vec<[Vector2<K>; 2]>, from: Vector2<K>, to: Vector2<K>) -> Self {
        portals.push([to.clone(), to]);

        Self {
            portals,
            apex: from.clone(),
            left: from.clone(),
            right: from.clone(),
            path: Vec::from([from]),
            curr_portal_index: 0,
            left_index: 0,
            right_index: 0,
        }
    }

    // XXX: This constructor might not be the best fit here, it may fit better
    // in a different module.
    pub fn new_from_mesh_triangles<M, FaceId>(
        mesh: &M,
        corridor: &[FaceId],
        from: Vector2<K>,
        to: Vector2<K>,
    ) -> PortalFunnel<K>
    where
        M: FaceContourArray<K, 3, FaceId = FaceId>
            + FacesSharedVerticesConstN<K, 2, FaceId = FaceId>,
    {
        let mut portals = Vec::with_capacity(corridor.len() - 1);

        for window in corridor.windows(2) {
            let (face_from, face_to) = (&window[0], &window[1]);
            let mut portal = mesh.faces_shared_vertices(face_from, face_to).unwrap();
            // XXX: perhaps the algorithm can be rewritten to avoid this swap
            // here?
            portal.swap(0, 1);

            portals.push(portal);
        }

        PortalFunnel::new(portals, from, to)
    }

    pub fn step(&mut self) -> ControlFlow<(), Option<Vector2<K>>> {
        if self.curr_portal_index >= self.portals.len() {
            return ControlFlow::Break(());
        }

        let portal = self.portals[self.curr_portal_index].clone();
        let new_left = portal[0].clone();
        let new_right = portal[1].clone();

        // Note that the comparison direction is the opposite of what is in the
        // version of this algorithm from Mikko Mononen's blog (linked in this
        // file's header).
        //
        // This is because the `triarea2()` function defined there has the
        // opposite sign to the natural ordering of the ternary perp dot
        // product.
        if Vector2::tpdp(self.apex.clone(), self.right.clone(), new_right.clone()) >= K::zero() {
            if self.apex == self.right
                || Vector2::tpdp(self.apex.clone(), self.left.clone(), new_right.clone())
                    < K::zero()
            {
                self.right = new_right;
                self.right_index = self.curr_portal_index;
            } else {
                self.path.push(self.left.clone());

                self.apex = self.left.clone();
                self.right = self.apex.clone();

                let new_apex_index = self.left_index;
                self.right_index = new_apex_index;

                self.curr_portal_index = new_apex_index + 1;

                return ControlFlow::Continue(Some(self.apex.clone()));
            }
        } else if Vector2::tpdp(self.apex.clone(), self.left.clone(), new_left.clone()) <= K::zero()
        {
        }

        if Vector2::tpdp(self.apex.clone(), self.left.clone(), new_left.clone()) <= K::zero() {
            if self.apex == self.left
                || Vector2::tpdp(self.apex.clone(), self.right.clone(), new_left.clone())
                    > K::zero()
            {
                self.left = new_left;
                self.left_index = self.curr_portal_index;
            } else {
                self.path.push(self.right.clone());

                self.apex = self.right.clone();
                self.left = self.apex.clone();

                let new_apex_index = self.right_index;
                self.left_index = new_apex_index;

                self.curr_portal_index = new_apex_index + 1;

                return ControlFlow::Continue(Some(self.apex.clone()));
            }
        }

        self.curr_portal_index += 1;

        ControlFlow::Continue(None)
    }

    pub fn run_to(&mut self, to: Vector2<K>) -> Vec<Vector2<K>> {
        while self.step().is_continue() {}

        //if self.path.last() != Some(&to) {
        self.path.push(to);
        //}

        core::mem::take(&mut self.path)
    }
}
