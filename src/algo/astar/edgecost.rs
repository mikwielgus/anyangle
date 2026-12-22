// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0

use core::ops::ControlFlow;

use alloc::vec::Vec;
use numlike::alg::AddTomagmaKit;
use numlike::elem::FnZero;

use crate::algo::astar::ImplicitGraphAstar;
use crate::mesh::traits::{EdgeCost, GraphPathfinder, NodeNeighbors};

#[derive(Clone, Debug)]
pub struct EdgecostGraphDijkstra<NodeId, D> {
    astar: ImplicitGraphAstar<NodeId, D>,
}

impl<NodeId, D> EdgecostGraphDijkstra<NodeId, D>
where
    NodeId: Clone + Ord,
    D: AddTomagmaKit + FnZero,
{
    pub fn astar(&self) -> &ImplicitGraphAstar<NodeId, D> {
        &self.astar
    }

    pub fn new(start: NodeId, goal: NodeId) -> Self {
        Self {
            astar: ImplicitGraphAstar::new(start, goal.clone()),
        }
    }

    pub fn step<M>(&mut self, mesh: &M) -> ControlFlow<Option<&mut Self>, NodeId>
    where
        M: NodeNeighbors + EdgeCost<D, NodeId = NodeId>,
    {
        self.step_filtered(mesh, |_, _| true)
    }

    pub fn step_filtered<M>(
        &mut self,
        mesh: &M,
        filter: impl Fn(&NodeId, &NodeId) -> bool,
    ) -> ControlFlow<Option<&mut Self>, NodeId>
    where
        M: NodeNeighbors + EdgeCost<D, NodeId = NodeId>,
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
        M: NodeNeighbors + EdgeCost<D, NodeId = NodeId>,
    {
        self.run_filtered(mesh, |_, _| true)
    }

    pub fn run_filtered<M>(
        &mut self,
        mesh: &M,
        filter: impl Fn(&NodeId, &NodeId) -> bool,
    ) -> Option<&mut Self>
    where
        M: NodeNeighbors + EdgeCost<D, NodeId = NodeId>,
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
        M: NodeNeighbors + EdgeCost<D, NodeId = NodeId>,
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
        M: NodeNeighbors + EdgeCost<D, NodeId = NodeId>,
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
        M: NodeNeighbors + EdgeCost<D, NodeId = NodeId>,
    {
        let mut new_nodes = Vec::new();

        for neighbor in mesh
            .node_neighbors(curr)
            .filter(|adjacent| filter(curr, adjacent))
        {
            new_nodes.push((mesh.edge_cost(curr, &neighbor), D::zero(), neighbor));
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

impl<G, NodeId, D> GraphPathfinder<G> for EdgecostGraphDijkstra<NodeId, D>
where
    NodeId: Clone + Ord,
    D: AddTomagmaKit + FnZero,
    G: NodeNeighbors + EdgeCost<D, NodeId = NodeId>,
{
    type Cost = D;

    fn new(_graph: &G, start: G::NodeId, goal: G::NodeId) -> Self {
        EdgecostGraphDijkstra::new(start, goal)
    }

    fn find_path_filtered(
        &mut self,
        graph: &G,
        filter: impl Fn(&G::NodeId, &G::NodeId) -> bool,
    ) -> Option<Vec<G::NodeId>> {
        Some(self.run_filtered(graph, filter)?.reconstruct_path())
    }

    fn path_cost(graph: &G, path: &[G::NodeId]) -> Self::Cost {
        let mut cost = D::zero();

        for window in path.windows(2) {
            cost = cost + graph.edge_cost(&window[0], &window[1]);
        }

        cost
    }
}
