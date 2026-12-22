// SPDX-FileCopyrightText: 2026 anyangle contributors
//
// SPDX-License-Identifier: MIT OR Apache-2.0

use anyangle::{
    algo::{
        astar::{StraightlineGraphAstar, Yen},
        funnel::PortalFunnel,
    },
    mesh::triangle::{DelaunayMesh, DelaunayTriangleId, MultilayerDelaunayMesh},
    mlfa::{Contours, Navmesher, PolygonWithData},
};
use core::ops::ControlFlow;
use eframe::egui::{self, Color32, Pos2, Sense, Stroke, Ui, Vec2};
use numlike::types::Vector2;
use std::f32::consts::TAU;

const NUM_LAYERS: usize = 4;
const YEN_PATH_STROKE: f32 = 5.0;
const SCENE_DIM_ALPHA: u8 = 95;

fn layer_color(layer_index: usize) -> Color32 {
    let hue = (layer_index as f32 / NUM_LAYERS.max(1) as f32) * 360.0;
    let (r, g, b) = hsv_to_rgb(hue, 0.72, 1.0);

    Color32::from_rgb((r * 255.0) as u8, (g * 255.0) as u8, (b * 255.0) as u8)
}

fn interlamina_color(inter_index: usize, inter_count: usize) -> Color32 {
    let hue = (inter_index as f32 / inter_count.max(1) as f32) * 110.0 + 125.0;
    let (r, g, b) = hsv_to_rgb(hue, 0.55, 1.0);

    Color32::from_rgb((r * 255.0) as u8, (g * 255.0) as u8, (b * 255.0) as u8)
}

fn hsv_to_rgb(h: f32, s: f32, v: f32) -> (f32, f32, f32) {
    let c = v * s;
    let hh = (h / 60.0).rem_euclid(6.0);
    let x = c * (1.0 - (hh % 2.0 - 1.0).abs());
    let m = v - c;

    let (rp, gp, bp) = match hh as i32 {
        0 => (c, x, 0.0),
        1 => (x, c, 0.0),
        2 => (0.0, c, x),
        3 => (0.0, x, c),
        4 => (x, 0.0, c),
        _ => (c, 0.0, x),
    };

    (rp + m, gp + m, bp + m)
}

fn with_alpha(color: Color32, alpha: u8) -> Color32 {
    Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), alpha)
}

fn yen_path_color(index: usize) -> Color32 {
    let hue = index as f32 * 53.0 % 360.0;
    let (r, g, b) = hsv_to_rgb(hue, 0.9, 1.0);

    Color32::from_rgb((r * 255.0) as u8, (g * 255.0) as u8, (b * 255.0) as u8)
}

fn funnel_taut_points(
    layer_mesh: &DelaunayMesh<i32>,
    faces: &[DelaunayTriangleId],
    origin: [i32; 2],
    destination: [i32; 2],
) -> Vec<[i32; 2]> {
    let mut funnel = PortalFunnel::new_from_mesh_triangles(
        layer_mesh,
        faces,
        Vector2 {
            x: origin[0],
            y: origin[1],
        },
        Vector2 {
            x: destination[0],
            y: destination[1],
        },
    );

    funnel
        .run_to(Vector2 {
            x: destination[0],
            y: destination[1],
        })
        .into_iter()
        .map(|point| [point.x, point.y])
        .collect()
}

fn is_point_in_triangle(p: [i32; 2], triangle: &[[i32; 2]; 3]) -> bool {
    let mut has_pos = false;
    let mut has_neg = false;

    for index in 0..3 {
        let a = triangle[index];
        let b = triangle[(index + 1) % 3];
        let cross = cross_i64(a, b, p);

        if cross > 0 {
            has_pos = true;
        }

        if cross < 0 {
            has_neg = true;
        }
    }

    !(has_pos && has_neg)
}

fn locate_triangle(
    mesh: &MultilayerDelaunayMesh<i32>,
    point: [i32; 2],
    layer_visible: &[bool],
) -> Option<(usize, DelaunayTriangleId)> {
    let mut found = None;

    for (layer_index, layer) in mesh.layers().iter().enumerate() {
        if !layer_visible[layer_index] {
            continue;
        }

        for (triangle_index, triangle) in layer.vertices().iter().enumerate() {
            let triangle = [
                [triangle[0].x, triangle[0].y],
                [triangle[1].x, triangle[1].y],
                [triangle[2].x, triangle[2].y],
            ];

            if is_point_in_triangle(point, &triangle) {
                found = Some((layer_index, DelaunayTriangleId::new(triangle_index)));
            }
        }
    }

    found
}

fn cross_i64(o: [i32; 2], a: [i32; 2], b: [i32; 2]) -> i64 {
    let oa_x = (a[0] - o[0]) as i64;
    let oa_y = (a[1] - o[1]) as i64;
    let ob_x = (b[0] - o[0]) as i64;
    let ob_y = (b[1] - o[1]) as i64;

    oa_x * ob_y - oa_y * ob_x
}

fn convex_hull(mut points: Vec<[i32; 2]>) -> Vec<[i32; 2]> {
    points.sort_by(|p, q| p[0].cmp(&q[0]).then_with(|| p[1].cmp(&q[1])));
    points.dedup_by(|a, b| a[0] == b[0] && a[1] == b[1]);

    if points.len() <= 2 {
        return points;
    }

    let mut lower = Vec::new();

    for &p in &points {
        while lower.len() >= 2 && cross_i64(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 0
        {
            lower.pop();
        }

        lower.push(p);
    }

    let mut upper = Vec::new();

    for &p in points.iter().rev() {
        while upper.len() >= 2 && cross_i64(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 0
        {
            upper.pop();
        }

        upper.push(p);
    }

    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

struct XorShift64(u64);

impl XorShift64 {
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;

        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }

    fn next_f32(&mut self) -> f32 {
        (self.next_u64() as f32) / (u64::MAX as f32)
    }

    fn next_range_i32(&mut self, lo: i32, hi: i32) -> i32 {
        if hi <= lo {
            return lo;
        }

        lo + (self.next_u64() % (hi - lo + 1) as u64) as i32
    }
}

fn random_convex_polygon(
    rng: &mut XorShift64,
    center: [i32; 2],
    radius_max: i32,
    count: usize,
) -> PolygonWithData<i32, ()> {
    let mut pts = Vec::with_capacity(count);

    for _ in 0..count {
        let angle = rng.next_f32() * TAU;
        let rf = radius_max as f32 * (0.35 + 0.65 * rng.next_f32());
        let x = center[0] as f32 + rf * angle.cos();
        let y = center[1] as f32 + rf * angle.sin();

        pts.push([x.round() as i32, y.round() as i32]);
    }

    let mut hull = convex_hull(pts);

    if hull.len() < 3 {
        let r = radius_max.max(12);

        hull = vec![
            [center[0] - r, center[1] - r],
            [center[0] + r, center[1] - r],
            [center[0], center[1] + r],
        ];
    }

    PolygonWithData {
        exterior: hull
            .into_iter()
            .map(|p| Vector2 { x: p[0], y: p[1] })
            .collect(),
        interiors: Vec::new(),
        data: (),
    }
}

struct ViewerApp {
    holes: Vec<(usize, Vec<Vector2<i32>>)>,
    navmesher: Navmesher<i32, ()>,
    layer_visible: Vec<bool>,
    interlamina_visible: Vec<bool>,
    active_layer: usize,
    active_parallel_row: usize,
    zoom: f32,
    pan: Vec2,
    rng: XorShift64,
    origin: Option<[i32; 2]>,
    destination: Option<[i32; 2]>,
    triangle_path: Option<(usize, Vec<DelaunayTriangleId>)>,
    taut_path: Option<Vec<[i32; 2]>>,
    yen_path_variants: Option<(usize, Vec<Vec<DelaunayTriangleId>>)>,
    yen_taut_paths: Vec<Vec<[i32; 2]>>,
    max_shortest_paths: usize,
}

impl ViewerApp {
    fn new() -> Self {
        let boundary = [[0_i32, 0], [1200, 0], [1100, 900], [600, 1000], [80, 820]];
        let parallel_inflations = [20_i32];
        let rail_offsets = [5_i32];

        let navmesher = Navmesher::<i32, ()>::new(
            boundary.iter().copied(),
            NUM_LAYERS,
            parallel_inflations,
            rail_offsets,
        );

        let n_layers = navmesher.navmeshes()[0].layers().len();
        let n_inter = n_layers.saturating_sub(1);

        Self {
            holes: Vec::new(),
            navmesher,
            layer_visible: vec![true; n_layers],
            interlamina_visible: vec![true; n_inter],
            active_layer: 0,
            active_parallel_row: 0,
            zoom: 0.7,
            pan: Vec2::new(40.0, 760.0),
            rng: XorShift64(0xC0FFEE_u64),
            origin: None,
            destination: None,
            triangle_path: None,
            taut_path: None,
            yen_path_variants: None,
            yen_taut_paths: Vec::new(),
            max_shortest_paths: 8,
        }
    }

    fn clear_triangle_path(&mut self) {
        self.triangle_path = None;
        self.taut_path = None;
        self.yen_path_variants = None;
        self.yen_taut_paths.clear();
    }

    fn is_yen_overlay_active(&self) -> bool {
        !self.yen_taut_paths.is_empty()
    }

    fn triangle_on_any_yen_path(&self, layer_index: usize, triangle_index: usize) -> bool {
        self.yen_path_variants
            .as_ref()
            .is_some_and(|(path_layer, variants)| {
                *path_layer == layer_index
                    && variants
                        .iter()
                        .any(|path| path.iter().any(|face| face.index() == triangle_index))
            })
    }

    fn find_triangle_path(&mut self) {
        let (Some(origin), Some(destination)) = (self.origin, self.destination) else {
            return;
        };

        let mesh = &self.navmesher.navmeshes()[self.active_parallel_row];
        let Some((origin_layer, start)) = locate_triangle(mesh, origin, &self.layer_visible) else {
            self.triangle_path = None;
            return;
        };
        let Some((destination_layer, goal)) =
            locate_triangle(mesh, destination, &self.layer_visible)
        else {
            self.triangle_path = None;
            return;
        };

        if origin_layer != destination_layer {
            return;
        };

        let layer_mesh: &DelaunayMesh<i32> = &mesh.layers()[origin_layer];
        let mut search = StraightlineGraphAstar::new(layer_mesh, start, goal);

        loop {
            match search.step(layer_mesh) {
                ControlFlow::Continue(_) => {}
                ControlFlow::Break(Some(_)) => break,
                ControlFlow::Break(None) => {
                    self.triangle_path = None;
                    return;
                }
            }
        }

        let goal_face = search.astar().goal();
        let faces = search.reconstruct_path_to(goal_face);
        let taut_path = funnel_taut_points(layer_mesh, &faces, origin, destination);

        self.yen_path_variants = None;
        self.yen_taut_paths.clear();
        self.triangle_path = Some((origin_layer, faces));
        self.taut_path = if taut_path.len() >= 2 {
            Some(taut_path)
        } else {
            None
        };
    }

    fn find_k_shortest_paths(&mut self) {
        let (Some(origin), Some(destination)) = (self.origin, self.destination) else {
            return;
        };

        let mesh = &self.navmesher.navmeshes()[self.active_parallel_row];
        let Some((origin_layer, start)) = locate_triangle(mesh, origin, &self.layer_visible) else {
            self.clear_triangle_path();
            return;
        };
        let Some((destination_layer, goal)) =
            locate_triangle(mesh, destination, &self.layer_visible)
        else {
            self.clear_triangle_path();
            return;
        };

        if origin_layer != destination_layer {
            return;
        }

        let variants = {
            let layer_mesh: &DelaunayMesh<i32> = &mesh.layers()[origin_layer];
            let mut yen = Yen::<DelaunayTriangleId, i32>::new(start, goal, self.max_shortest_paths);

            loop {
                match yen.run_path::<
                    DelaunayMesh<i32>,
                    StraightlineGraphAstar<DelaunayTriangleId, Vector2<i32>, i32>,
                >(layer_mesh) {
                    ControlFlow::Continue(_) => {}
                    ControlFlow::Break(Some(_)) => break,
                    ControlFlow::Break(None) => {
                        self.clear_triangle_path();
                        return;
                    }
                }
            }

            yen.paths().to_vec()
        };

        if variants.is_empty() {
            self.clear_triangle_path();
            return;
        }

        let layer_mesh: &DelaunayMesh<i32> = &mesh.layers()[origin_layer];
        let yen_taut_paths = variants
            .iter()
            .map(|faces| funnel_taut_points(layer_mesh, faces, origin, destination))
            .filter(|path| path.len() >= 2)
            .collect();

        self.triangle_path = None;
        self.taut_path = None;
        self.yen_path_variants = Some((origin_layer, variants));
        self.yen_taut_paths = yen_taut_paths;
    }

    fn world_to_screen(&self, p: [i32; 2]) -> Pos2 {
        Pos2::new(
            self.pan.x + p[0] as f32 * self.zoom,
            self.pan.y - p[1] as f32 * self.zoom,
        )
    }

    fn screen_to_world(&self, screen: Pos2) -> [i32; 2] {
        let wx = (screen.x - self.pan.x) / self.zoom;
        let wy = (self.pan.y - screen.y) / self.zoom;

        [wx.round() as i32, wy.round() as i32]
    }

    fn draw_closed_polyline(
        &self,
        painter: &egui::Painter,
        points: &[Vector2<i32>],
        stroke: Stroke,
    ) {
        if points.len() < 2 {
            return;
        }

        let screen: Vec<Pos2> = points
            .iter()
            .map(|p| self.world_to_screen([p.x, p.y]))
            .collect();

        painter.add(egui::Shape::closed_line(screen, stroke));
    }

    fn paint_scene(&self, painter: &egui::Painter) {
        let mesh = &self.navmesher.navmeshes()[self.active_parallel_row];
        let dim_scene = self.is_yen_overlay_active();
        let scene_alpha = |alpha: u8| {
            if dim_scene {
                alpha.min(SCENE_DIM_ALPHA)
            } else {
                alpha
            }
        };

        let n_inter = self.interlamina_visible.len();

        for (inter_i, &is_visible) in self.interlamina_visible.iter().enumerate() {
            if !is_visible {
                continue;
            }

            let accent = interlamina_color(inter_i, n_inter.max(1));
            let stroke = Stroke::new(4.25, with_alpha(accent, scene_alpha(235)));
            let inter = &self.navmesher.laminate().interlaminas()[inter_i];

            for polygon in inter.main().polygons().values() {
                self.draw_closed_polyline(painter, polygon.exterior(), stroke);

                for interior in polygon.interiors() {
                    self.draw_closed_polyline(
                        painter,
                        interior,
                        Stroke::new(3.0, with_alpha(accent, scene_alpha(220))),
                    );
                }
            }
        }

        for (layer_i, layer) in mesh.layers().iter().enumerate().rev() {
            if !self.layer_visible[layer_i] {
                continue;
            }

            let fill = layer_color(layer_i);
            let base_fill_alpha = if layer_i == self.active_layer { 50 } else { 30 };
            let fill_a = with_alpha(fill, scene_alpha(base_fill_alpha));
            let stroke = Stroke::new(
                if layer_i == self.active_layer {
                    1.0
                } else {
                    0.6
                },
                with_alpha(fill, scene_alpha(140)),
            );

            for (triangle_index, verts) in layer.vertices().iter().enumerate() {
                let is_on_path = if dim_scene {
                    self.triangle_on_any_yen_path(layer_i, triangle_index)
                } else {
                    self.triangle_path
                        .as_ref()
                        .is_some_and(|(path_layer, path)| {
                            *path_layer == layer_i
                                && path.iter().any(|face| face.index() == triangle_index)
                        })
                };
                let tri = [
                    self.world_to_screen([verts[0].x, verts[0].y]),
                    self.world_to_screen([verts[1].x, verts[1].y]),
                    self.world_to_screen([verts[2].x, verts[2].y]),
                ];
                let (fill_a, stroke) = if is_on_path {
                    let corridor_alpha = if dim_scene { 55 } else { 90 };

                    (
                        with_alpha(Color32::from_rgb(255, 220, 60), scene_alpha(corridor_alpha)),
                        Stroke::new(
                            2.5,
                            with_alpha(Color32::from_rgb(255, 220, 60), scene_alpha(200)),
                        ),
                    )
                } else {
                    (fill_a, stroke)
                };

                painter.add(egui::Shape::convex_polygon(tri.to_vec(), fill_a, stroke));
            }
        }

        let origin_fill = if dim_scene {
            with_alpha(Color32::from_rgb(80, 220, 120), SCENE_DIM_ALPHA)
        } else {
            Color32::from_rgb(80, 220, 120)
        };
        let destination_fill = if dim_scene {
            with_alpha(Color32::from_rgb(240, 90, 90), SCENE_DIM_ALPHA)
        } else {
            Color32::from_rgb(240, 90, 90)
        };

        if let Some(origin) = self.origin {
            painter.circle_filled(self.world_to_screen(origin), 7.0, origin_fill);
            painter.circle_stroke(
                self.world_to_screen(origin),
                7.0,
                Stroke::new(2.0, with_alpha(Color32::WHITE, scene_alpha(255))),
            );
        }

        if let Some(destination) = self.destination {
            painter.circle_filled(self.world_to_screen(destination), 7.0, destination_fill);
            painter.circle_stroke(
                self.world_to_screen(destination),
                7.0,
                Stroke::new(2.0, with_alpha(Color32::WHITE, scene_alpha(255))),
            );
        }

        if dim_scene {
            for (path_index, taut_path) in self.yen_taut_paths.iter().enumerate() {
                let screen: Vec<Pos2> = taut_path
                    .iter()
                    .map(|&point| self.world_to_screen(point))
                    .collect();

                if screen.len() >= 2 {
                    painter.add(egui::Shape::line(
                        screen,
                        Stroke::new(YEN_PATH_STROKE, yen_path_color(path_index)),
                    ));
                }
            }
        } else if let Some(taut_path) = &self.taut_path {
            let screen: Vec<Pos2> = taut_path
                .iter()
                .map(|&point| self.world_to_screen(point))
                .collect();

            if screen.len() >= 2 {
                painter.add(egui::Shape::line(
                    screen,
                    Stroke::new(3.5, Color32::from_rgb(64, 196, 255)),
                ));
            }
        } else if let (Some(origin), Some(destination)) = (self.origin, self.destination) {
            painter.line_segment(
                [
                    self.world_to_screen(origin),
                    self.world_to_screen(destination),
                ],
                Stroke::new(1.5, Color32::from_rgba_unmultiplied(255, 255, 255, 140)),
            );
        }
    }

    fn side_panel(&mut self, ui: &mut Ui) {
        let n_layers = self.layer_visible.len();
        let n_rows = self.navmesher.navmeshes().len();

        ui.heading("Navmesher");
        ui.label(format!("{NUM_LAYERS} layers"));
        ui.separator();

        ui.label("Lamina layers");

        for i in 0..n_layers {
            ui.horizontal(|ui| {
                ui.radio_value(&mut self.active_layer, i, "");
                ui.checkbox(
                    &mut self.layer_visible[i],
                    egui::RichText::new(format!("layer {i}")).color(layer_color(i)),
                );
            });
        }

        ui.separator();
        ui.label("Parallel row");

        for r in 0..n_rows {
            ui.radio_value(
                &mut self.active_parallel_row,
                r,
                format!("row {r} (core / peripheral)"),
            );
        }

        if !self.interlamina_visible.is_empty() {
            ui.separator();
            ui.label("Interlaminas");

            let n_inter = self.interlamina_visible.len();
            for (i, v) in self.interlamina_visible.iter_mut().enumerate() {
                ui.checkbox(
                    v,
                    egui::RichText::new(format!("between {i} and {}", i + 1))
                        .color(interlamina_color(i, n_inter)),
                );
            }
        }

        ui.separator();
        ui.label("Left-click: origin");
        ui.label("Right-click: destination");
        ui.label("Middle-click: insert hole on all visible layers");
        ui.label("Middle-drag: pan");
        ui.label("Scroll: zoom");
        ui.label(format!("zoom: {:.2}", self.zoom));

        ui.separator();

        match self.origin {
            Some(p) => ui.label(format!("origin: [{}, {}]", p[0], p[1])),
            None => ui.label("origin: (none)"),
        };

        match self.destination {
            Some(p) => ui.label(format!("destination: [{}, {}]", p[0], p[1])),
            None => ui.label("destination: (none)"),
        };

        ui.separator();

        let can_find = self.origin.is_some() && self.destination.is_some();

        if ui
            .add_enabled(can_find, egui::Button::new("Find triangle path"))
            .clicked()
        {
            self.find_triangle_path();
        }

        ui.add(egui::Slider::new(&mut self.max_shortest_paths, 1..=16).text("k shortest paths"));

        if ui
            .add_enabled(can_find, egui::Button::new("Find k shortest paths (Yen)"))
            .clicked()
        {
            self.find_k_shortest_paths();
        }

        if let Some((layer, variants)) = &self.yen_path_variants {
            ui.label(format!("Yen: {} paths on layer {layer}", variants.len()));
        }

        if self.is_yen_overlay_active() {
            ui.label(format!(
                "showing {} taut paths (bright overlay)",
                self.yen_taut_paths.len()
            ));
        }

        if let Some((layer, path)) = &self.triangle_path {
            ui.label(format!(
                "triangle path: {} triangles on layer {layer}",
                path.len()
            ));
        }

        if let Some(taut_path) = &self.taut_path {
            ui.label(
                egui::RichText::new(format!("taut path: {} points", taut_path.len()))
                    .color(Color32::from_rgb(64, 196, 255)),
            );
        }
    }
}

impl eframe::App for ViewerApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        egui::Panel::left("controls")
            .resizable(true)
            .default_size(240.0)
            .show(ui, |ui| {
                self.side_panel(ui);
            });

        egui::CentralPanel::default().show(ui, |ui| {
            let (response, painter) =
                ui.allocate_painter(ui.available_size(), Sense::click_and_drag());
            let rect = response.rect;

            let canvas_gray = if self.is_yen_overlay_active() { 8 } else { 12 };

            painter.rect_filled(rect, 0.0, Color32::from_gray(canvas_gray));

            if response.hovered() {
                let scroll = ui.input(|i| i.smooth_scroll_delta.y);

                if scroll != 0.0 {
                    let zoom_prev = self.zoom;
                    let pointer = response.hover_pos().unwrap_or(rect.center());

                    self.zoom *= 1.0 + scroll * 0.0015;
                    self.zoom = self.zoom.clamp(0.15, 12.0);

                    let ratio = self.zoom / zoom_prev;

                    self.pan.x = pointer.x - (pointer.x - self.pan.x) * ratio;
                    self.pan.y = pointer.y - (pointer.y - self.pan.y) * ratio;
                }
            }

            if response.dragged_by(egui::PointerButton::Middle) {
                self.pan += response.drag_delta();
            }

            if response.clicked_by(egui::PointerButton::Middle)
                && !response.dragged_by(egui::PointerButton::Middle)
                && let Some(pos) = response.interact_pointer_pos()
            {
                let center = self.screen_to_world(pos);
                let radius = self.rng.next_range_i32(28, 96);
                let poly = random_convex_polygon(&mut self.rng, center, radius, 9);
                let visible_layers: Vec<usize> = self
                    .layer_visible
                    .iter()
                    .enumerate()
                    .filter_map(|(layer, &is_visible)| is_visible.then_some(layer))
                    .collect();

                for &layer in &visible_layers {
                    self.holes.push((layer, poly.exterior.clone()));
                    self.navmesher.insert_polygon(layer.into(), poly.clone());
                }

                self.clear_triangle_path();
            }

            if response.clicked_by(egui::PointerButton::Primary)
                && let Some(pos) = response.interact_pointer_pos()
            {
                self.origin = Some(self.screen_to_world(pos));
                self.clear_triangle_path();
            }

            if response.clicked_by(egui::PointerButton::Secondary)
                && !response.dragged_by(egui::PointerButton::Secondary)
                && let Some(pos) = response.interact_pointer_pos()
            {
                self.destination = Some(self.screen_to_world(pos));
                self.clear_triangle_path();
            }

            self.paint_scene(&painter);
        });
    }
}

fn main() -> eframe::Result {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1280.0, 800.0])
            .with_title("anyangle Navmesher viewer"),
        ..Default::default()
    };

    eframe::run_native(
        "anyangle Navmesher viewer",
        options,
        Box::new(|_cc| Ok(Box::new(ViewerApp::new()))),
    )
}
