// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0

#[allow(unused)]
use anyangle::algo::diagonal_taxicab as alg_dgtc;
#[allow(unused)]
use anyangle::math::diagonal_taxicab as math_dgtc;

use std::process::exit;

type Scalar = i64;

fn parse_grid_point(inp: &str) -> [Scalar; 2] {
    let parts: Box<[_]> = inp.split(',').collect();
    if parts.len() != 2 {
        eprintln!(
            "ERROR: grid point {:?} does not follow expected format \"X,Y\"",
            inp
        );
        exit(1);
    }

    [
        parts[0].parse().expect("integer"),
        parts[1].parse().expect("integer"),
    ]
}

fn main() {
    use clap::{arg, command, value_parser};

    let matches = command!()
        .arg(arg!([FROM] "grid point to start from").required(true))
        .arg(arg!([TO] "grid point to end at").required(true))
        .arg(
            arg!(-s --scale <SCALE> "multiplier for coordinates")
                .required(false)
                .value_parser(value_parser!(Scalar)),
        )
        .get_matches();

    let scale = matches.get_one::<Scalar>("scale").cloned().unwrap_or(1);
    let start_point = parse_grid_point(&matches.get_one::<String>("FROM").unwrap());
    let end_point = parse_grid_point(&matches.get_one::<String>("TO").unwrap());

    let steps = math_dgtc::plot_line_by_bresenham(
        start_point[0],
        start_point[1],
        end_point[0],
        end_point[1],
    );

    println!(r#"<?xml version="1.0" encoding="UTF-8"?>"#);
    println!(r#"<svg xmlns="http://www.w3.org/2000/svg">"#);
    println!(r#"  <style>line {{ stroke: #000; stroke-width: 1; }}</style>"#);
    for line in steps.array_windows::<2>() {
        println!(
            "  <line x1=\"{}\" y1=\"{}\" x2=\"{}\" y2=\"{}\" />",
            scale * line[0][0],
            scale * line[0][1],
            scale * line[1][0],
            scale * line[1][1]
        );
    }
    println!("</svg>");
}
