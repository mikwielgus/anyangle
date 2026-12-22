// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0

use core::cmp::Reverse;
use core::ops::ControlFlow;

use alloc::collections::{BTreeSet, BinaryHeap};
use alloc::vec::Vec;
use numlike::alg::AddTomagmaKit;

use crate::mesh::traits::{GraphPathfinder, Noded};

pub struct Yen<NodeId, D> {
    start: NodeId,
    goal: NodeId,
    max_paths: usize,
    shortest_paths: Vec<Vec<NodeId>>,
    candidate_paths: BinaryHeap<Reverse<(D, Vec<NodeId>)>>,
    done_base_path_count: usize,
}

impl<NodeId, D> Yen<NodeId, D>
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

    pub fn run_path<G, P>(&mut self, graph: &G) -> ControlFlow<Option<&mut Self>, Vec<NodeId>>
    where
        G: Noded<NodeId = NodeId>,
        P: GraphPathfinder<G, Cost = D>,
    {
        if self.shortest_paths.len() >= self.max_paths {
            return ControlFlow::Break(Some(self));
        }

        if self.shortest_paths.is_empty() {
            let mut finder = P::new(graph, self.start.clone(), self.goal.clone());

            let Some(initial_path) = finder.find_path_filtered(graph, |_, _| true) else {
                return ControlFlow::Break(None);
            };

            self.shortest_paths.push(initial_path.clone());

            return ControlFlow::Continue(initial_path);
        }

        if self.done_base_path_count < self.shortest_paths.len() {
            let root = self.shortest_paths[self.done_base_path_count].clone();

            self.make_candidates::<G, P>(graph, &root);
            self.done_base_path_count += 1;
        }

        let Some(new_best_path) = self.candidate_paths.pop().map(|rv| rv.0.1) else {
            return ControlFlow::Break(Some(self));
        };

        self.shortest_paths.push(new_best_path.clone());

        ControlFlow::Continue(new_best_path)
    }

    fn make_candidates<G, P>(&mut self, graph: &G, base_path: &[NodeId])
    where
        G: Noded<NodeId = NodeId>,
        P: GraphPathfinder<G, Cost = D>,
    {
        if base_path.len() < 2 {
            return;
        }

        for spur_index in 0..base_path.len() - 1 {
            let mut removed_edges = BTreeSet::new();
            let mut removed_nodes = BTreeSet::new();

            for previous_path in &self.shortest_paths {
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
            let mut finder = P::new(graph, spur_node.clone(), self.goal.clone());

            let Some(spur_path) = finder.find_path_filtered(graph, |from, to| {
                !(removed_edges.contains(&(from, to)) || removed_edges.contains(&(to, from)))
                    && !removed_nodes.contains(to)
            }) else {
                continue;
            };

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
                .push(Reverse((P::path_cost(graph, &full_path), full_path)));
        }
    }
}
