// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0

use core::cmp::Reverse;
use core::ops::{ControlFlow, Sub};

use alloc::collections::{BTreeSet, BinaryHeap};
use alloc::vec::Vec;
use numlike::alg::AddTomagmaKit;
use numlike::fns::Mag;

use crate::algo::astar::StraightlineGraphAstar;
use crate::mesh::traits::{NodeNeighbors, NodePosition};

pub struct StraightlineYen<NodeId, D> {
    start: NodeId,
    goal: NodeId,
    max_paths: usize,
    shortest_paths: Vec<Vec<NodeId>>,
    candidate_paths: BinaryHeap<Reverse<(D, Vec<NodeId>)>>,
    done_base_path_count: usize,
}

impl<NodeId, D> StraightlineYen<NodeId, D>
where
    NodeId: Clone + Ord,
    D: AddTomagmaKit,
{
    pub fn paths(&self) -> &[Vec<NodeId>] {
        &self.shortest_paths
    }

    pub fn new(start: NodeId, goal: NodeId, max_paths: usize) -> Self {
        Self {
            start,
            goal,
            max_paths,
            shortest_paths: Vec::new(),
            candidate_paths: BinaryHeap::new(),
            done_base_path_count: 0,
        }
    }

    pub fn run_path<M, V>(&mut self, mesh: &M) -> ControlFlow<Option<&mut Self>, Vec<NodeId>>
    where
        V: Clone + Sub<Output = V> + Mag<Output = D>,
        M: NodeNeighbors + NodePosition<NodeId = NodeId, Position = V>,
    {
        // Reached the amount of paths requested. Algorithm finishes successfully..
        if self.shortest_paths.len() >= self.max_paths {
            return ControlFlow::Break(Some(self));
        }

        // No path has been found yet. So the algorithm is stepping for the first time.
        if self.shortest_paths.is_empty() {
            // TODO?: A* could be stepped too.
            let mut astar = StraightlineGraphAstar::<NodeId, V, D>::new(
                mesh,
                self.start.clone(),
                self.goal.clone(),
            );

            if astar.run(mesh).is_none() {
                return ControlFlow::Break(None);
            }

            let initial_path = astar.reconstruct_path();
            self.shortest_paths.push(initial_path.clone());

            return ControlFlow::Continue(initial_path);
        }

        if self.done_base_path_count < self.shortest_paths.len() {
            let root = self.shortest_paths[self.done_base_path_count].clone();

            self.make_candidates(mesh, &root);
            self.done_base_path_count += 1;
        }

        let Some(new_best_path) = self.candidate_paths.pop().map(|rv| rv.0.1) else {
            return ControlFlow::Break(Some(self));
        };

        self.shortest_paths.push(new_best_path.clone());

        ControlFlow::Continue(new_best_path)
    }

    fn make_candidates<M, V>(&mut self, mesh: &M, base_path: &[NodeId])
    where
        V: Clone + Sub<Output = V> + Mag<Output = D>,
        M: NodeNeighbors + NodePosition<NodeId = NodeId, Position = V>,
    {
        // A path with only two nodes has nothing to deviate from, so return
        // immediately.
        if base_path.len() < 2 {
            return;
        }

        for spur_index in 0..base_path.len() - 1 {
            let mut removed_edges = BTreeSet::new();
            let mut removed_nodes = BTreeSet::new();

            for previous_path in &self.shortest_paths {
                // This len check may be superfluous.
                if previous_path.len() <= spur_index + 1 {
                    continue;
                }

                if previous_path[..=spur_index] != base_path[..=spur_index] {
                    continue;
                }

                removed_edges.insert((&previous_path[spur_index], &previous_path[spur_index + 1]));
            }

            for node in base_path.iter().take(spur_index) {
                removed_nodes.insert(node.clone());
            }

            let spur_node = base_path[spur_index].clone();
            let mut astar = StraightlineGraphAstar::new(mesh, spur_node.clone(), self.goal.clone());

            if astar
                .run_filtered(mesh, |from, to| {
                    !(removed_edges.contains(&(from, to)) || removed_edges.contains(&(to, from)))
                        && !removed_nodes.contains(to)
                })
                .is_none()
            {
                continue;
            }

            let spur_path = astar.reconstruct_path();

            if spur_path.first() != Some(&spur_node) {
                continue;
            }

            let mut full_path = base_path[..=spur_index].to_vec();

            full_path.extend_from_slice(&spur_path[1..]);

            if self.shortest_paths.iter().any(|path| path == &full_path)
                || self
                    .candidate_paths
                    .iter()
                    .any(|Reverse((_, path))| path == &full_path)
            {
                continue;
            }

            self.candidate_paths
                .push(Reverse((Self::path_cost(mesh, &full_path), full_path)));
        }
    }

    fn path_cost<M, V>(mesh: &M, path: &[NodeId]) -> D
    where
        V: Clone + Sub<Output = V> + Mag<Output = D>,
        M: NodeNeighbors + NodePosition<NodeId = NodeId, Position = V>,
    {
        let mut cost = D::default();

        for window in path.windows(2) {
            let from = mesh.node_position(&window[0]);
            let to = mesh.node_position(&window[1]);

            cost = cost + (to - from).mag();
        }

        cost
    }
}
