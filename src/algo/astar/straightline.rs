// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0

use core::ops::{ControlFlow, Sub};

use alloc::vec::Vec;
use numlike::alg::AddTomagmaKit;
use numlike::fns::Mag;

use crate::algo::astar::ImplicitGraphAstar;
use crate::mesh::traits::{GraphPathfinder, NodeNeighbors, NodePosition};

#[derive(Clone, Debug)]
pub struct StraightlineGraphAstar<NodeId, V, D> {
    astar: ImplicitGraphAstar<NodeId, D>,
    // TODO: this should actually be able to run fine in 3D as well, so it
    // should be parametrized over the vector, not the scalar.
    goal: V,
}

impl<NodeId, V, D> StraightlineGraphAstar<NodeId, V, D>
where
    NodeId: Clone + Ord,
    V: Clone + Sub<Output = V> + Mag<Output = D>,
    D: AddTomagmaKit,
{
    pub fn astar(&self) -> &ImplicitGraphAstar<NodeId, D> {
        &self.astar
    }

    pub fn goal(&self) -> &V {
        &self.goal
    }

    pub fn new<M>(mesh: &M, start: NodeId, goal: NodeId) -> Self
    where
        M: NodeNeighbors + NodePosition<NodeId = NodeId, Position = V>,
    {
        Self {
            astar: ImplicitGraphAstar::new(start, goal.clone()),
            goal: mesh.node_position(&goal),
        }
    }

    pub fn step<M>(&mut self, mesh: &M) -> ControlFlow<Option<&mut Self>, NodeId>
    where
        M: NodeNeighbors + NodePosition<NodeId = NodeId, Position = V>,
    {
        self.step_filtered(mesh, |_, _| true)
    }

    pub fn step_filtered<M>(
        &mut self,
        mesh: &M,
        filter: impl Fn(&NodeId, &NodeId) -> bool,
    ) -> ControlFlow<Option<&mut Self>, NodeId>
    where
        M: NodeNeighbors + NodePosition<NodeId = NodeId, Position = V>,
    {
        let curr = self.astar.curr_graph_node().clone();
        let new_nodes = self.neighbors_filtered(mesh, &curr, filter);

        match self.astar.expand(&new_nodes) {
            ControlFlow::Continue(face_id) => ControlFlow::Continue(face_id),
            ControlFlow::Break(None) => ControlFlow::Break(None),
            ControlFlow::Break(Some(_)) => ControlFlow::Break(Some(self)),
        }
    }

    pub fn run<M>(&mut self, mesh: &M) -> Option<&mut Self>
    where
        M: NodeNeighbors + NodePosition<NodeId = NodeId, Position = V>,
    {
        self.run_filtered(mesh, |_, _| true)
    }

    pub fn run_filtered<M>(
        &mut self,
        mesh: &M,
        filter: impl Fn(&NodeId, &NodeId) -> bool,
    ) -> Option<&mut Self>
    where
        M: NodeNeighbors + NodePosition<NodeId = NodeId, Position = V>,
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
        M: NodeNeighbors + NodePosition<NodeId = NodeId, Position = V>,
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
        M: NodeNeighbors + NodePosition<NodeId = NodeId, Position = V>,
    {
        let start_time = std::time::Instant::now();

        self.run_while(mesh, || start_time.elapsed() < timeout)
    }

    fn neighbors_filtered<M>(
        &self,
        mesh: &M,
        curr: &NodeId,
        filter: impl Fn(&NodeId, &NodeId) -> bool,
    ) -> Vec<(D, D, NodeId)>
    where
        M: NodeNeighbors + NodePosition<NodeId = NodeId, Position = V>,
    {
        let curr_centroid = mesh.node_position(curr);
        let mut new_nodes = Vec::new();

        for adjacent in mesh
            .node_neighbors(curr)
            .filter(|adjacent| filter(curr, adjacent))
        {
            let adjacent_centroid = mesh.node_position(&adjacent);

            // Note that `Vector2::mag()` actually calls `isqrt`, not `sqrt`,
            // for integer types. (FIXME)
            let edge_cost = (adjacent_centroid.clone() - curr_centroid.clone()).mag();
            let heuristic = (self.goal.clone() - adjacent_centroid.clone()).mag();

            new_nodes.push((edge_cost, heuristic, adjacent));
        }

        new_nodes
    }

    pub fn reconstruct_path(&self) -> Vec<NodeId> {
        self.astar.reconstruct_path()
    }

    pub fn reconstruct_path_to(&self, end: &NodeId) -> Vec<NodeId> {
        self.astar.reconstruct_path_to(end)
    }
}

impl<G, NodeId, V, D> GraphPathfinder<G> for StraightlineGraphAstar<NodeId, V, D>
where
    NodeId: Clone + Ord,
    V: Clone + Sub<Output = V> + Mag<Output = D>,
    D: AddTomagmaKit,
    G: NodeNeighbors + NodePosition<NodeId = NodeId, Position = V>,
{
    type Cost = D;

    fn new(graph: &G, start: G::NodeId, goal: G::NodeId) -> Self {
        StraightlineGraphAstar::new(graph, start, goal)
    }

    fn find_path_filtered(
        &mut self,
        graph: &G,
        filter: impl Fn(&G::NodeId, &G::NodeId) -> bool,
    ) -> Option<Vec<G::NodeId>> {
        Some(self.run_filtered(graph, filter)?.reconstruct_path())
    }

    fn path_cost(graph: &G, path: &[G::NodeId]) -> Self::Cost {
        let mut cost = D::default();

        for window in path.windows(2) {
            let from = graph.node_position(&window[0]);
            let to = graph.node_position(&window[1]);

            cost = cost + (to - from).mag();
        }

        cost
    }
}
