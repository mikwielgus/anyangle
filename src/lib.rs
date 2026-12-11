// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0

#![allow(clippy::type_complexity)]
#![cfg_attr(not(feature = "std"), no_std)]

extern crate alloc;

pub mod algo;
pub mod diagonal_taxicab;
pub mod flat;
mod layer;
pub mod math;
pub mod mesh;
pub mod mlfa;

pub use layer::LayerId;
