// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0

use core::ops::{ControlFlow, Sub};

use alloc::vec::Vec;
use numlike::alg::AddTomagmaKit;
use numlike::fns::Mag;

use crate::algo::astar::GraphAstar;
use crate::mesh::traits::{FaceAdjacents, FaceCentroid};

#[derive(Clone, Debug)]
pub struct StraightlineAstar<FaceId, V, D> {
    astar: GraphAstar<FaceId, D>,
    // TODO: this should actually be able to run fine in 3D as well, so it
    // should be parametrized over the vector, not the scalar.
    goal: V,
}

impl<FaceId, V, D> StraightlineAstar<FaceId, V, D>
where
    FaceId: Clone + Ord,
    V: Clone + Sub<Output = V> + Mag<Output = D>,
    D: AddTomagmaKit,
{
    pub fn astar(&self) -> &GraphAstar<FaceId, D> {
        &self.astar
    }

    pub fn goal(&self) -> &V {
        &self.goal
    }

    pub fn new<M>(mesh: &M, start: FaceId, goal: FaceId) -> Self
    where
        M: FaceAdjacents + FaceCentroid<V, FaceId = FaceId>,
    {
        Self {
            astar: GraphAstar::new(start, goal.clone()),
            goal: mesh.face_centroid(&goal),
        }
    }

    pub fn step<M>(&mut self, mesh: &M) -> ControlFlow<Option<&mut Self>, FaceId>
    where
        M: FaceAdjacents + FaceCentroid<V, FaceId = FaceId>,
    {
        self.step_filtered(mesh, |_, _| true)
    }

    pub fn step_filtered<M>(
        &mut self,
        mesh: &M,
        filter: impl Fn(&FaceId, &FaceId) -> bool,
    ) -> ControlFlow<Option<&mut Self>, FaceId>
    where
        M: FaceAdjacents + FaceCentroid<V, FaceId = FaceId>,
    {
        let curr = self.astar.curr_graph_node().clone();
        let new_nodes = self.adjacents_filtered(mesh, &curr, filter);

        match self.astar.expand(&new_nodes) {
            ControlFlow::Continue(face_id) => ControlFlow::Continue(face_id),
            ControlFlow::Break(None) => ControlFlow::Break(None),
            ControlFlow::Break(Some(_)) => ControlFlow::Break(Some(self)),
        }
    }

    pub fn run<M>(&mut self, mesh: &M) -> Option<&mut Self>
    where
        M: FaceAdjacents + FaceCentroid<V, FaceId = FaceId>,
    {
        self.run_filtered(mesh, |_, _| true)
    }

    pub fn run_filtered<M>(
        &mut self,
        mesh: &M,
        filter: impl Fn(&FaceId, &FaceId) -> bool,
    ) -> Option<&mut Self>
    where
        M: FaceAdjacents + FaceCentroid<V, FaceId = FaceId>,
    {
        loop {
            match self.step_filtered(mesh, &filter) {
                ControlFlow::Continue(..) => {}
                ControlFlow::Break(Some(..)) => return Some(self),
                ControlFlow::Break(None) => return None,
            }
        }
    }

    pub fn run_while<M>(
        &mut self,
        mesh: &M,
        mut shall_continue: impl FnMut() -> bool,
    ) -> ControlFlow<Option<&mut Self>>
    where
        M: FaceAdjacents + FaceCentroid<V, FaceId = FaceId>,
    {
        while shall_continue() {
            match self.step(mesh) {
                ControlFlow::Continue(..) => {}
                ControlFlow::Break(None) => return ControlFlow::Break(None),
                ControlFlow::Break(Some(..)) => return ControlFlow::Break(Some(self)),
            }
        }

        ControlFlow::Continue(())
    }

    #[cfg(feature = "std")]
    pub fn run_for<M>(
        &mut self,
        mesh: &M,
        timeout: std::time::Duration,
    ) -> ControlFlow<Option<&mut Self>>
    where
        M: FaceAdjacents + FaceCentroid<V, FaceId = FaceId>,
    {
        let start_time = std::time::Instant::now();

        self.run_while(mesh, || start_time.elapsed() < timeout)
    }

    /*fn adjacents<M>(&self, mesh: &M, curr: &FaceId) -> Vec<(D, D, FaceId)>
    where
        M: FaceAdjacents + FaceCentroid<K, FaceId = FaceId>,
    {
        self.adjacents_filtered(mesh, curr, |_, _| true)
    }*/

    fn adjacents_filtered<M>(
        &self,
        mesh: &M,
        curr: &FaceId,
        filter: impl Fn(&FaceId, &FaceId) -> bool,
    ) -> Vec<(D, D, FaceId)>
    where
        M: FaceAdjacents + FaceCentroid<V, FaceId = FaceId>,
    {
        let curr_centroid = mesh.face_centroid(curr);
        let mut new_nodes = Vec::new();

        for adjacent in mesh
            .face_adjacents(&curr)
            .filter(|adjacent| filter(curr, adjacent))
        {
            let adjacent_centroid = mesh.face_centroid(&adjacent);

            // Note that `Vector2::mag()` actually calls `isqrt`, not `sqrt`,
            // for integer types.
            let edge_cost = (adjacent_centroid.clone() - curr_centroid.clone()).mag();
            let heuristic = (self.goal.clone() - adjacent_centroid.clone()).mag();

            new_nodes.push((edge_cost, heuristic, adjacent));
        }

        new_nodes
    }

    pub fn reconstruct_path(&self) -> Vec<FaceId> {
        self.astar.reconstruct_path()
    }

    pub fn reconstruct_path_to(&self, end: &FaceId) -> Vec<FaceId> {
        self.astar.reconstruct_path_to(end)
    }
}
