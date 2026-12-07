// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0
//! Diagonal taxicab rendering (deciding on a 45° embedding into the plane)

mod dijkstra;
pub use dijkstra::*;

mod subdivide;
pub use subdivide::*;
