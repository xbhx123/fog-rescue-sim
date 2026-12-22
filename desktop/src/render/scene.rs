//! CPU mesh construction from the backend track contract (Y-up coordinates).

use bytemuck::{Pod, Zeroable};
use glam::{Vec2, Vec3};

use crate::render::atlas::{Atlas, UvRect, ATLAS_H, ATLAS_W};
use crate::types::{Frame, Track, TrackPayload};

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct Vertex {
    pub pos: [f32; 3],
    pub normal: [f32; 3],
    pub color: [f32; 4],
    pub uv: [f32; 2],
}

#[derive(Clone, Debug)]
pub struct Mesh {
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
    pub arena_h: f32,
    white_uv: [f32; 2],
}

impl Default for Mesh {
    fn default() -> Self {
        Self {
            vertices: Vec::new(),
            indices: Vec::new(),
            arena_h: ARENA_HEIGHT_DEFAULT,
            white_uv: [0.5 / ATLAS_W as f32, 0.5 / ATLAS_H as f32],
        }
    }
}

impl Mesh {
    pub fn with_height(arena_h: f32) -> Self {
        Self { arena_h, ..Self::default() }
    }

    fn push_vertex(&mut self, p: Vec2, y: f32, normal: [f32; 3], color: [f32; 4]) -> u32 {
        self.push_vertex_uv(p, y, normal, color, self.white_uv)
    }

    fn push_vertex_uv(
        &mut self,
        p: Vec2,
        y: f32,
        normal: [f32; 3],
        color: [f32; 4],
        uv: [f32; 2],
    ) -> u32 {
        let idx = self.vertices.len() as u32;
        self.vertices.push(Vertex {
            pos: [p.x, y, self.arena_h - p.y],
            normal,
            color,
            uv,
        });
        idx
    }

    /// Vertical textured quad facing `normal`; `right` points to the viewer's right.
    #[allow(clippy::too_many_arguments)]
    fn add_textured_quad(
        &mut self,
        center: Vec2,
        right: Vec2,
        width: f32,
        y0: f32,
        y1: f32,
        normal: [f32; 3],
        uv: UvRect,
        tint: [f32; 4],
    ) {
        let bl = center - right * (width * 0.5);
        let br = center + right * (width * 0.5);
        let i = self.vertices.len() as u32;
        self.push_vertex_uv(bl, y0, normal, tint, [uv.u0, uv.v1]);
        self.push_vertex_uv(br, y0, normal, tint, [uv.u1, uv.v1]);
        self.push_vertex_uv(br, y1, normal, tint, [uv.u1, uv.v0]);
        self.push_vertex_uv(bl, y1, normal, tint, [uv.u0, uv.v0]);
        self.indices.extend_from_slice(&[i, i + 1, i + 2, i, i + 2, i + 3]);
    }

    fn add_textured_floor(&mut self, center: Vec2, w: f32, d: f32, yaw: f32, h: f32, uv: UvRect, tint: [f32; 4]) {
        let (s, c) = yaw.sin_cos();
        let hw = w * 0.5;
        let hd = d * 0.5;
        let p = |x: f32, y: f32| center + Vec2::new(c * x - s * y, s * x + c * y);
        let n = [0.0, 1.0, 0.0];
        let i = self.vertices.len() as u32;
        self.push_vertex_uv(p(-hw, -hd), h, n, tint, [uv.u0, uv.v1]);
        self.push_vertex_uv(p(hw, -hd), h, n, tint, [uv.u1, uv.v1]);
        self.push_vertex_uv(p(hw, hd), h, n, tint, [uv.u1, uv.v0]);
        self.push_vertex_uv(p(-hw, hd), h, n, tint, [uv.u0, uv.v0]);
        self.indices.extend_from_slice(&[i, i + 1, i + 2, i, i + 2, i + 3]);
    }

    fn push_triangle(&mut self, a: u32, b: u32, c: u32) {
        self.indices.extend_from_slice(&[a, b, c]);
    }

    fn add_quad(&mut self, a: Vec2, b: Vec2, c: Vec2, d: Vec2, y: f32, normal: [f32; 3], color: [f32; 4]) {
        let i = self.vertices.len() as u32;
        self.push_vertex(a, y, normal, color);
        self.push_vertex(b, y, normal, color);
        self.push_vertex(c, y, normal, color);
        self.push_vertex(d, y, normal, color);
        self.indices.extend_from_slice(&[i, i + 1, i + 2, i, i + 2, i + 3]);
    }

    fn add_rect_axis(&mut self, x0: f32, x1: f32, y0: f32, y1: f32, h: f32, color: [f32; 4]) {
        self.add_quad(
            Vec2::new(x0, y0),
            Vec2::new(x1, y0),
            Vec2::new(x1, y1),
            Vec2::new(x0, y1),
            h,
            [0.0, 1.0, 0.0],
            color,
        );
    }

    fn add_rect_rot(&mut self, center: Vec2, w: f32, d: f32, yaw: f32, h: f32, color: [f32; 4]) {
        let (s, c) = yaw.sin_cos();
        let hw = w * 0.5;
        let hd = d * 0.5;
        let p = |x: f32, z: f32| center + Vec2::new(c * x - s * z, s * x + c * z);
        self.add_quad(p(-hw, -hd), p(hw, -hd), p(hw, hd), p(-hw, hd), h, [0.0, 1.0, 0.0], color);
    }

    fn add_line(&mut self, center: Vec2, w: f32, d: f32, yaw: f32, h: f32, color: [f32; 4]) {
        self.add_rect_rot(center, w, d, yaw, h, color);
    }

    fn add_prism(
        &mut self,
        poly: &[Vec2],
        y0: f32,
        y1: f32,
        top_color: [f32; 4],
        side_color: [f32; 4],
    ) {
        if poly.len() < 3 {
            return;
        }
        let n = poly.len();
        for i in 0..n {
            let a = poly[i];
            let b = poly[(i + 1) % n];
            let edge = b - a;
            // 2D normal (edge.y, -edge.x) maps to 3D (n.x, 0, -n.y).
            let n = Vec2::new(edge.y, -edge.x).normalize_or_zero();
            let normal = [n.x, 0.0, -n.y];
            let i0 = self.push_vertex(a, y0, normal, side_color);
            let i1 = self.push_vertex(b, y0, normal, side_color);
            let i2 = self.push_vertex(b, y1, normal, side_color);
            let i3 = self.push_vertex(a, y1, normal, side_color);
            self.indices.extend_from_slice(&[i0, i1, i2, i0, i2, i3]);
        }
        let base = self.vertices.len() as u32;
        for p in poly {
            self.push_vertex(*p, y1, [0.0, 1.0, 0.0], top_color);
        }
        for i in 1..(n as u32 - 1) {
            self.push_triangle(base, base + i, base + i + 1);
        }
    }

    fn add_beam(&mut self, a: Vec2, b: Vec2, y: f32, width: f32, color: [f32; 4]) {
        let dir = (b - a).normalize_or_zero();
        if dir.length_squared() < 1e-6 {
            return;
        }
        let n = Vec2::new(-dir.y, dir.x) * (width * 0.5);
        self.add_quad(a - n, a + n, b + n, b - n, y, [0.0, 1.0, 0.0], color);
    }

    fn add_box(&mut self, center: Vec2, w: f32, d: f32, yaw: f32, y0: f32, y1: f32, top: [f32; 4], side: [f32; 4]) {
        let (s, c) = yaw.sin_cos();
        let hw = w * 0.5;
        let hd = d * 0.5;
        let p = |x: f32, z: f32| center + Vec2::new(c * x - s * z, s * x + c * z);
        let poly = [p(-hw, -hd), p(hw, -hd), p(hw, hd), p(-hw, hd)];
        self.add_prism(&poly, y0, y1, top, side);
    }

    fn push_v3(&mut self, pos: Vec3, normal: Vec3, color: [f32; 4]) -> u32 {
        let idx = self.vertices.len() as u32;
        let n = normal.normalize_or_zero();
        self.vertices.push(Vertex {
            pos: pos.to_array(),
            normal: [n.x, n.y, n.z],
            color,
            uv: self.white_uv,
        });
        idx
    }

    fn add_quad_v3(&mut self, a: Vec3, b: Vec3, c: Vec3, d: Vec3, normal: Vec3, color: [f32; 4]) {
        let i = self.push_v3(a, normal, color);
        self.push_v3(b, normal, color);
        self.push_v3(c, normal, color);
        self.push_v3(d, normal, color);
        self.indices.extend_from_slice(&[i, i + 1, i + 2, i, i + 2, i + 3]);
    }

    #[allow(clippy::too_many_arguments)]
    fn add_cylinder_y(
        &mut self,
        center: Vec2,
        r_bot: f32,
        r_top: f32,
        y0: f32,
        y1: f32,
        segs: usize,
        top_col: [f32; 4],
        side_col: [f32; 4],
    ) {
        let h = (y1 - y0).max(1e-5);
        let slope_y = (r_bot - r_top) / h;
        let base_side = self.vertices.len() as u32;
        for i in 0..=segs {
            let a = i as f32 / segs as f32 * std::f32::consts::TAU;
            let (sa, ca) = a.sin_cos();
            let p_bot = Vec2::new(center.x + r_bot * ca, center.y + r_bot * sa);
            let p_top = Vec2::new(center.x + r_top * ca, center.y + r_top * sa);
            let n = Vec3::new(ca, slope_y, -sa).normalize_or_zero();
            self.push_vertex(p_bot, y0, n.to_array(), side_col);
            self.push_vertex(p_top, y1, n.to_array(), side_col);
        }
        for i in 0..segs as u32 {
            let k = base_side + i * 2;
            self.indices.extend_from_slice(&[k, k + 2, k + 3, k, k + 3, k + 1]);
        }
        if r_top > 1e-5 {
            let c_idx = self.push_vertex(center, y1, [0.0, 1.0, 0.0], top_col);
            let ring_base = self.vertices.len() as u32;
            for i in 0..=segs {
                let a = i as f32 / segs as f32 * std::f32::consts::TAU;
                let p = Vec2::new(center.x + r_top * a.cos(), center.y + r_top * a.sin());
                self.push_vertex(p, y1, [0.0, 1.0, 0.0], top_col);
            }
            for i in 0..segs as u32 {
                self.push_triangle(c_idx, ring_base + i, ring_base + i + 1);
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn add_smooth_dome(
        &mut self,
        center: Vec2,
        radius: f32,
        y_base: f32,
        height: f32,
        segs: usize,
        rings: usize,
        color: [f32; 4],
    ) {
        let base = self.vertices.len() as u32;
        for ri in 0..=rings {
            let t = ri as f32 / rings as f32;
            let r = radius * t;
            let ang_p = t * std::f32::consts::FRAC_PI_2;
            let y = y_base + height * ang_p.cos();
            let radial_slope = height * (std::f32::consts::FRAC_PI_2 / radius.max(1e-4)) * ang_p.sin();
            for si in 0..=segs {
                let a = si as f32 / segs as f32 * std::f32::consts::TAU;
                let (sa, ca) = a.sin_cos();
                let p = Vec2::new(center.x + r * ca, center.y + r * sa);
                let n = Vec3::new(ca * radial_slope, 1.0, -sa * radial_slope).normalize_or_zero();
                self.push_vertex(p, y, n.to_array(), color);
            }
        }
        let stride = (segs + 1) as u32;
        for ri in 0..rings as u32 {
            for si in 0..segs as u32 {
                let a = base + ri * stride + si;
                let b = a + 1;
                let c = a + stride;
                let d = c + 1;
                self.indices.extend_from_slice(&[a, c, d, a, d, b]);
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn add_uv_sphere(
        &mut self,
        center: Vec2,
        y_center: f32,
        rx: f32,
        ry: f32,
        rz: f32,
        lon_segs: usize,
        lat_rings: usize,
        color: [f32; 4],
    ) {
        let base = self.vertices.len() as u32;
        for li in 0..=lat_rings {
            let v = li as f32 / lat_rings as f32;
            let phi = -std::f32::consts::FRAC_PI_2 + v * std::f32::consts::PI;
            let (sp, cp) = phi.sin_cos();
            for si in 0..=lon_segs {
                let u = si as f32 / lon_segs as f32;
                let theta = u * std::f32::consts::TAU;
                let (st, ct) = theta.sin_cos();
                let dx = cp * ct;
                let dy = sp;
                let dz = cp * st;
                let p = Vec2::new(center.x + rx * dx, center.y + rz * dz);
                let y = y_center + ry * dy;
                let n = Vec3::new(dx / rx.max(1e-4), dy / ry.max(1e-4), -dz / rz.max(1e-4)).normalize_or_zero();
                self.push_vertex(p, y, n.to_array(), color);
            }
        }
        let stride = (lon_segs + 1) as u32;
        for li in 0..lat_rings as u32 {
            for si in 0..lon_segs as u32 {
                let a = base + li * stride + si;
                let b = a + 1;
                let c = a + stride;
                let d = c + 1;
                self.indices.extend_from_slice(&[a, b, d, a, d, c]);
            }
        }
    }

    fn add_sign_post(&mut self, center: Vec2, height: f32) {
        let base_col = color_linear(38, 48, 66);
        let pole_col = color_linear(100, 116, 139);
        let collar_col = color_linear(51, 65, 85);
        self.add_cylinder_y(center, 0.022, 0.019, 0.0, 0.006, 16, base_col, base_col);
        self.add_cylinder_y(center, 0.007, 0.007, 0.006, height, 12, pole_col, pole_col);
        self.add_cylinder_y(center, 0.010, 0.010, (height - 0.010).max(0.010), height, 12, collar_col, collar_col);
    }

    fn add_local_box(
        &mut self,
        origin: Vec3,
        fwd: Vec3,
        up: Vec3,
        right: Vec3,
        center: Vec3,
        size: Vec3,
        top_col: [f32; 4],
        side_col: [f32; 4],
    ) {
        let hx = size.x * 0.5;
        let hy = size.y * 0.5;
        let hz = size.z * 0.5;
        let p = |x: f32, y: f32, z: f32| {
            origin + fwd * (center.x + x) + up * (center.y + y) + right * (center.z + z)
        };
        // Top (+up) & Bottom (-up)
        self.add_quad_v3(p(-hx, hy, -hz), p(hx, hy, -hz), p(hx, hy, hz), p(-hx, hy, hz), up, top_col);
        self.add_quad_v3(p(-hx, -hy, hz), p(hx, -hy, hz), p(hx, -hy, -hz), p(-hx, -hy, -hz), -up, side_col);
        // Front (+fwd) & Back (-fwd)
        self.add_quad_v3(p(hx, -hy, -hz), p(hx, -hy, hz), p(hx, hy, hz), p(hx, hy, -hz), fwd, side_col);
        self.add_quad_v3(p(-hx, -hy, hz), p(-hx, -hy, -hz), p(-hx, hy, -hz), p(-hx, hy, hz), -fwd, side_col);
        // Right (+right) & Left (-right)
        self.add_quad_v3(p(-hx, -hy, hz), p(hx, -hy, hz), p(hx, hy, hz), p(-hx, hy, hz), right, side_col);
        self.add_quad_v3(p(hx, -hy, -hz), p(-hx, -hy, -hz), p(-hx, hy, -hz), p(hx, hy, -hz), -right, side_col);
    }

    #[allow(clippy::too_many_arguments)]
    fn add_local_cyl(
        &mut self,
        origin: Vec3,
        axis_a: Vec3,
        axis_b: Vec3,
        axis_len: Vec3,
        center: Vec3,
        r_a: f32,
        r_b: f32,
        length: f32,
        segs: usize,
        cap_col: [f32; 4],
        side_col: [f32; 4],
    ) {
        let half = length * 0.5;
        let c0 = origin + axis_a * center.x + axis_b * center.y + axis_len * (center.z - half);
        let c1 = origin + axis_a * center.x + axis_b * center.y + axis_len * (center.z + half);
        let base = self.vertices.len() as u32;
        for i in 0..=segs {
            let a = i as f32 / segs as f32 * std::f32::consts::TAU;
            let (sa, ca) = a.sin_cos();
            let radial = axis_a * (ca * r_a) + axis_b * (sa * r_b);
            let n = (axis_a * (ca / r_a.max(1e-4)) + axis_b * (sa / r_b.max(1e-4))).normalize_or_zero();
            self.push_v3(c0 + radial, n, side_col);
            self.push_v3(c1 + radial, n, side_col);
        }
        for i in 0..segs as u32 {
            let k = base + i * 2;
            self.indices.extend_from_slice(&[k, k + 2, k + 3, k, k + 3, k + 1]);
        }
        let i0 = self.push_v3(c0, -axis_len, cap_col);
        let b0 = self.vertices.len() as u32;
        for i in 0..=segs {
            let a = i as f32 / segs as f32 * std::f32::consts::TAU;
            let radial = axis_a * (a.cos() * r_a) + axis_b * (a.sin() * r_b);
            self.push_v3(c0 + radial, -axis_len, cap_col);
        }
        for i in 0..segs as u32 {
            self.push_triangle(i0, b0 + i + 1, b0 + i);
        }
        let i1 = self.push_v3(c1, axis_len, cap_col);
        let b1 = self.vertices.len() as u32;
        for i in 0..=segs {
            let a = i as f32 / segs as f32 * std::f32::consts::TAU;
            let radial = axis_a * (a.cos() * r_a) + axis_b * (a.sin() * r_b);
            self.push_v3(c1 + radial, axis_len, cap_col);
        }
        for i in 0..segs as u32 {
            self.push_triangle(i1, b1 + i, b1 + i + 1);
        }
    }
}

pub const ARENA_HEIGHT_DEFAULT: f32 = 2.4;

fn srgb_channel(c: f32) -> f32 {
    if c <= 0.04045 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

pub fn hex_linear(hex: &str) -> [f32; 4] {
    let raw = hex.trim_start_matches('#');
    let parse = |i: usize| {
        raw.get(i..i + 2)
            .and_then(|s| u8::from_str_radix(s, 16).ok())
            .map(|v| srgb_channel(v as f32 / 255.0))
            .unwrap_or(0.5)
    };
    [parse(0), parse(2), parse(4), 1.0]
}

pub fn color_linear(r: u8, g: u8, b: u8) -> [f32; 4] {
    [
        srgb_channel(r as f32 / 255.0),
        srgb_channel(g as f32 / 255.0),
        srgb_channel(b as f32 / 255.0),
        1.0,
    ]
}

fn with_alpha(mut c: [f32; 4], a: f32) -> [f32; 4] {
    c[3] = a;
    c
}

/// Builds the static track. `arena_h` is encoded in Y-up coordinates (z = H - y).
pub fn build_static(payload: &TrackPayload, atlas: &Atlas) -> Mesh {
    build_static_with_qr_posts(payload, atlas, true)
}

/// Builds the static track with optional suppression of default QR sign posts so the
/// multi-board QR console can add/move/disable QR posts dynamically without leaving orphan poles.
pub fn build_static_with_qr_posts(
    payload: &TrackPayload,
    atlas: &Atlas,
    include_default_qr_post: bool,
) -> Mesh {
    let t = &payload.track;
    let w = t.arena.inner_width_m as f32;
    let h = t.arena.inner_height_m as f32;
    let mut mesh = Mesh::with_height(if h > 0.1 { h } else { ARENA_HEIGHT_DEFAULT });
    mesh.white_uv = atlas.white_uv();
    let bw = t.arena.yellow_border_width_m.max(0.03) as f32;
    let pure_white = [1.0, 1.0, 1.0, 1.0];

    let border = color_linear(250, 204, 21);
    let blue = hex_linear(&t.arena.surface_color);
    let blue = if t.arena.surface_color.is_empty() { color_linear(37, 99, 235) } else { blue };
    let road = color_linear(248, 250, 252);
    let black = color_linear(15, 23, 42);

    // Arena physical slab with studio dark-charcoal skirt, yellow border and blue interior.
    let skirt = color_linear(22, 26, 34);
    let slab_poly = [
        Vec2::new(-bw, -bw),
        Vec2::new(w + bw, -bw),
        Vec2::new(w + bw, h + bw),
        Vec2::new(-bw, h + bw),
    ];
    mesh.add_prism(&slab_poly, -0.048, -0.012, border, skirt);
    mesh.add_rect_axis(0.0, w, 0.0, h, -0.006, blue);

    // Roads: dark border strip then white driving strip; both built from sampled edges.
    for r in &t.roads {
        let road_bw = r.border_width_m.max(0.008) as f32;
        for pair in r.points.windows(2) {
            let (p0, p1) = (&pair[0], &pair[1]);
            let l0 = Vec2::new(p0.lx as f32, p0.ly as f32);
            let l1 = Vec2::new(p1.lx as f32, p1.ly as f32);
            let r0 = Vec2::new(p0.rx as f32, p0.ry as f32);
            let r1 = Vec2::new(p1.rx as f32, p1.ry as f32);
            let c0 = Vec2::new(p0.x as f32, p0.y as f32);
            let c1 = Vec2::new(p1.x as f32, p1.y as f32);
            let dir = (c1 - c0).normalize_or_zero();
            if dir.length_squared() < 1e-6 {
                continue;
            }
            let normal = Vec2::new(-dir.y, dir.x) * road_bw;
            let l0o = l0 + if l0.distance(c0) > 1e-4 { (l0 - c0).normalize() * road_bw } else { normal };
            let l1o = l1 + if l1.distance(c1) > 1e-4 { (l1 - c1).normalize() * road_bw } else { normal };
            let r0o = r0 + if r0.distance(c0) > 1e-4 { (r0 - c0).normalize() * road_bw } else { -normal };
            let r1o = r1 + if r1.distance(c1) > 1e-4 { (r1 - c1).normalize() * road_bw } else { -normal };
            mesh.add_quad(l0o, l1o, r1o, r0o, 0.001, [0.0, 1.0, 0.0], black);
            mesh.add_quad(l0, l1, r1, r0, 0.003, [0.0, 1.0, 0.0], road);
        }
    }

    // Parking bays and side bays: open-mouth white pads with crisp 3-sided borders & rear alignment tick.
    let pad_border = 0.012_f32;
    for bay in &t.parking_bays {
        let (x0, x1, y0, y1) = (bay.x0_m as f32, bay.x1_m as f32, bay.y0_m as f32, bay.y1_m as f32);
        if x1 > x0 && y1 > y0 {
            mesh.add_rect_axis(x0, x1, y0, y1, 0.0028, road);
            // Closed sides: west (x0), east (x1), south back wall (y0); north mouth (y1) stays open.
            mesh.add_rect_axis(x0 - pad_border * 0.5, x0 + pad_border * 0.5, y0, y1, 0.0036, black);
            mesh.add_rect_axis(x1 - pad_border * 0.5, x1 + pad_border * 0.5, y0, y1, 0.0036, black);
            mesh.add_rect_axis(x0 - pad_border * 0.5, x1 + pad_border * 0.5, y0, y0 + pad_border, 0.0036, black);
            // Subtle rear wheel-stop alignment T-tick inside the bay.
            let mid = (x0 + x1) * 0.5;
            mesh.add_rect_axis(mid - 0.036, mid + 0.036, y0 + 0.038, y0 + 0.044, 0.0035, black);
            mesh.add_rect_axis(mid - 0.003, mid + 0.003, y0 + pad_border, y0 + 0.044, 0.0035, black);
        }
    }
    for bay in &t.side_bays {
        let (x0, x1, y0, y1) = (bay.x0_m as f32, bay.x1_m as f32, bay.y0_m as f32, bay.y1_m as f32);
        if x1 > x0 && y1 > y0 {
            mesh.add_rect_axis(x0, x1, y0, y1, 0.0028, road);
            // Closed sides: south (y0), north (y1), east back wall (x1); west mouth (x0) stays open.
            mesh.add_rect_axis(x0, x1, y0 - pad_border * 0.5, y0 + pad_border * 0.5, 0.0036, black);
            mesh.add_rect_axis(x0, x1, y1 - pad_border * 0.5, y1 + pad_border * 0.5, 0.0036, black);
            mesh.add_rect_axis(x1 - pad_border, x1, y0 - pad_border * 0.5, y1 + pad_border * 0.5, 0.0036, black);
            let mid = (y0 + y1) * 0.5;
            mesh.add_rect_axis(x1 - 0.044, x1 - 0.038, mid - 0.034, mid + 0.034, 0.0035, black);
            mesh.add_rect_axis(x1 - 0.044, x1 - pad_border, mid - 0.003, mid + 0.003, 0.0035, black);
        }
    }

    let m = &t.markings;
    // Official-style road arrows (same 0.092 m polygon as the legacy scene).
    const ARROW_PTS: [(f32, f32); 7] = [
        (-0.042, -0.0045),
        (0.014, -0.0045),
        (0.014, -0.017),
        (0.050, 0.0),
        (0.014, 0.017),
        (0.014, 0.0045),
        (-0.042, 0.0045),
    ];
    for arrow in &m.arrows {
        let c = Vec2::new(arrow.x_m as f32, arrow.y_m as f32);
        let (s, co) = (arrow.yaw_rad as f32).sin_cos();
        let poly: Vec<Vec2> = ARROW_PTS
            .iter()
            .map(|(x, y)| c + Vec2::new(co * x - s * y, s * x + co * y))
            .collect();
        mesh.add_prism(&poly, 0.0038, 0.0042, black, black);
    }
    for gate in &m.fog_gates {
        let c = Vec2::new(gate.x_m as f32, gate.y_m as f32);
        let wgate = if gate.width_m > 0.0 { gate.width_m as f32 } else { 0.3 };
        // Transverse threshold stripe spanning cleanly between the two gate stanchions.
        mesh.add_line(c, 0.02, wgate, gate.yaw_rad as f32, 0.0042, black);
        let (s, co) = (gate.yaw_rad as f32).sin_cos();
        let lateral = Vec2::new(-s, co) * (wgate * 0.5);
        let base_c = color_linear(26, 34, 48);
        let col_c = color_linear(51, 65, 85);
        let cap_c = color_linear(148, 163, 184);
        for sign in [-1.0_f32, 1.0] {
            let post = c + lateral * sign;
            mesh.add_cylinder_y(post, 0.022, 0.019, 0.0, 0.008, 16, base_c, base_c);
            mesh.add_cylinder_y(post, 0.012, 0.011, 0.008, 0.132, 16, col_c, col_c);
            mesh.add_cylinder_y(post, 0.015, 0.014, 0.132, 0.145, 16, cap_c, cap_c);
        }
    }
    if let Some(sf) = &m.start_finish {
        // 2 x 10 checkerboard, matching the legacy start/finish pattern.
        let length = sf.length_m.max(0.05) as f32;
        let width = sf.width_m.max(0.1) as f32;
        let yaw = sf.yaw_rad as f32;
        let (s, co) = yaw.sin_cos();
        let c = Vec2::new(sf.x_m as f32, sf.y_m as f32);
        let cell_l = length / 2.0;
        let cell_w = width / 10.0;
        for r in 0..2 {
            for col in 0..10 {
                if (r + col) % 2 == 0 {
                    let fx = (r as f32 + 0.5) * cell_l - length * 0.5;
                    let lat = -((col as f32 + 0.5) * cell_w - width * 0.5);
                    let world = c + Vec2::new(co * fx - s * lat, s * fx + co * lat);
                    mesh.add_rect_rot(world, cell_l, cell_w, yaw, 0.0042, black);
                }
            }
        }
    }
    if let Some(sz) = &m.start_zone {
        let c = Vec2::new(sz.x_m as f32, sz.y_m as f32);
        let yaw = sz.yaw_rad as f32;
        mesh.add_rect_rot(
            c,
            sz.length_m as f32,
            sz.width_m as f32,
            yaw,
            0.0038,
            with_alpha(color_linear(254, 240, 138), 0.16),
        );
        // Yellow boundary strips around the start zone.
        let half_l = sz.length_m as f32 * 0.5;
        let half_w = sz.width_m as f32 * 0.5;
        let border = color_linear(234, 179, 8);
        let (s, co) = yaw.sin_cos();
        let at = |fx: f32, lat: f32| c + Vec2::new(co * fx - s * lat, s * fx + co * lat);
        mesh.add_line(at(0.0, half_w), sz.length_m as f32, 0.008, yaw, 0.0040, border);
        mesh.add_line(at(0.0, -half_w), sz.length_m as f32, 0.008, yaw, 0.0040, border);
        mesh.add_line(at(half_l, 0.0), 0.008, sz.width_m as f32, yaw, 0.0040, border);
        mesh.add_line(at(-half_l, 0.0), 0.008, sz.width_m as f32, yaw, 0.0040, border);
    }
    if let Some(cw) = &m.crosswalk {
        let c = Vec2::new(cw.x_m as f32, cw.y_m as f32);
        let stripes = 5;
        let length = cw.length_m as f32;
        let width = cw.width_m as f32;
        let stripe_w = width / (stripes as f32 * 2.0);
        let (s, co) = (cw.yaw_rad as f32).sin_cos();
        for i in 0..stripes {
            let t = (i as f32 + 0.5) / stripes as f32 - 0.5;
            let offset = Vec2::new(-s, co) * (t * width);
            // Stripe length follows the crosswalk direction, width sits across the road.
            mesh.add_line(c + offset, length, stripe_w, cw.yaw_rad as f32, 0.0042, black);
        }
    }

    // Moving fog cylinders are rendered from VehicleStateFrame (dynamic layer) each frame.
    for bump in &t.bumpy_zones {
        // White 7 mm waffle-grid mat on the inner branch (legacy box: bottom 0.001, top 0.008).
        let c = Vec2::new(bump.x_m as f32, bump.y_m as f32);
        let len = bump.length_m as f32;
        let wid = bump.width_m as f32;
        let yaw = bump.yaw_rad as f32;
        let mat_side = color_linear(226, 232, 240);
        mesh.add_box(c, len, wid, yaw, 0.001, 0.008, mat_side, mat_side);
        mesh.add_textured_floor(c, len, wid, yaw, 0.0082, atlas.uv("bumpy"), pure_white);
    }
    // Traversable smooth white cosine-dome low mounds with pale-blue perimeter ring.
    let dome_top = color_linear(248, 250, 252);
    let ring = color_linear(191, 219, 254);
    for mound in &t.low_mounds {
        let c = Vec2::new(mound.x_m as f32, mound.y_m as f32);
        let r = mound.radius_m.max(0.04) as f32;
        let h = mound.height_m.max(0.012) as f32;
        mesh.add_cylinder_y(c, r * 1.04, r * 1.03, 0.0030, 0.0044, 24, ring, ring);
        mesh.add_smooth_dome(c, r, 0.0042, h, 24, 6, dome_top);
    }
    let white = color_linear(255, 255, 255);
    let frame_dark = color_linear(51, 65, 85);

    // Parking bay signs: smooth cylindrical metal post + framed white board facing east (+x).
    for bay in &t.parking_bays {
        let sy = bay
            .sign_y_m
            .or(t.parking_meta.sign_y_m)
            .unwrap_or(bay.y0_m - 0.05) as f32;
        let c = Vec2::new(bay.center_x_m as f32, sy);
        mesh.add_sign_post(c, 0.075);
        mesh.add_box(c, 0.012, 0.135, 0.0, 0.075, 0.19, white, frame_dark);
        // Physical slot order is west-to-east (the order of parking_bays in the track data).
        let slot = t
            .parking_bays
            .iter()
            .position(|b| (b.x0_m - bay.x0_m).abs() < 1e-6)
            .unwrap_or(0)
            .min(3);
        let key = ["bay:slot0", "bay:slot1", "bay:slot2", "bay:slot3"][slot];
        mesh.add_textured_quad(
            c + Vec2::new(0.0068, 0.0),
            Vec2::new(0.0, 1.0),
            0.135,
            0.075,
            0.19,
            [1.0, 0.0, 0.0],
            atlas.uv(key),
            pure_white,
        );
    }

    // One combined "A B" sign for the side bays, facing north (-z).
    if !t.side_bays.is_empty() {
        let x_max = t.side_bays.iter().map(|b| b.x1_m as f32).fold(f32::MIN, f32::max);
        let y_min = t.side_bays.iter().map(|b| b.y0_m as f32).fold(f32::MAX, f32::min);
        let y_max = t.side_bays.iter().map(|b| b.y1_m as f32).fold(f32::MIN, f32::max);
        let (sx, sy) = t
            .side_bays_meta
            .sign_pos_m
            .map(|p| (p[0] as f32, p[1] as f32))
            .unwrap_or((x_max + 0.05, 0.5 * (y_min + y_max)));
        let c = Vec2::new(sx, sy);
        mesh.add_sign_post(c, 0.075);
        mesh.add_box(c, 0.135, 0.012, 0.0, 0.075, 0.185, white, frame_dark);
        mesh.add_textured_quad(
            c + Vec2::new(0.0, 0.0070),
            Vec2::new(-1.0, 0.0),
            0.135,
            0.075,
            0.185,
            [0.0, 0.0, -1.0],
            atlas.uv("side:AB"),
            pure_white,
        );
    }

    // Posts for traffic signs and reference markers stay static; their boards live
    // in a separate layer because they billboard toward the FPV camera.
    for ts in &m.traffic_signs {
        let c = Vec2::new(ts.x_m as f32, ts.y_m as f32);
        mesh.add_sign_post(c, 0.070);
    }
    for sm in &m.sign_markers {
        if include_default_qr_post || sm.kind.contains("red") {
            let c = Vec2::new(sm.x_m as f32, sm.y_m as f32);
            mesh.add_sign_post(c, 0.075);
        }
    }
    mesh
}

/// One physical QR hint board placement rendered using atlas slot `hint:{slot}`.
#[derive(Clone, Copy, Debug)]
pub struct QrBoardRenderSpec {
    pub slot: usize,
    pub x_m: f32,
    pub y_m: f32,
    pub yaw_rad: f32,
}

/// Builds posts for active QR boards so they appear cleanly in shadow, global and FPV passes.
pub fn build_qr_posts(track: &Track, qr_boards: Option<&[QrBoardRenderSpec]>) -> Mesh {
    let h = if track.arena.inner_height_m > 0.1 {
        track.arena.inner_height_m as f32
    } else {
        ARENA_HEIGHT_DEFAULT
    };
    let mut mesh = Mesh::with_height(h);
    if let Some(boards) = qr_boards {
        for b in boards {
            mesh.add_sign_post(Vec2::new(b.x_m, b.y_m), 0.075);
        }
    } else {
        for sm in &track.markings.sign_markers {
            if !sm.kind.contains("red") {
                mesh.add_sign_post(Vec2::new(sm.x_m as f32, sm.y_m as f32), 0.075);
            }
        }
    }
    mesh
}

/// One sign board that follows the camera during the FPV pass (Three.js billboardSigns).
#[derive(Clone, Copy, Debug)]
pub struct BillboardSpec {
    pub center: Vec2,
    pub width: f32,
    pub y0: f32,
    pub y1: f32,
    pub uv: UvRect,
    pub tint: [f32; 4],
}

/// Builds sign boards in their default (global-view) orientation and returns the
/// specifications needed to re-orient them toward the FPV camera each frame.
pub fn build_sign_layer(track: &Track, atlas: &Atlas) -> (Mesh, Vec<BillboardSpec>) {
    build_sign_layer_with_qr(track, atlas, None)
}

/// Same as `build_sign_layer`, optionally replacing the single default QR hint board
/// with up to 4 positioned boards mapped to atlas slots `hint:0..3`.
pub fn build_sign_layer_with_qr(
    track: &Track,
    atlas: &Atlas,
    qr_boards: Option<&[QrBoardRenderSpec]>,
) -> (Mesh, Vec<BillboardSpec>) {
    let h = if track.arena.inner_height_m > 0.1 {
        track.arena.inner_height_m as f32
    } else {
        ARENA_HEIGHT_DEFAULT
    };
    let mut mesh = Mesh::with_height(h);
    mesh.white_uv = atlas.white_uv();
    let white = color_linear(255, 255, 255);
    let pure_white = [1.0, 1.0, 1.0, 1.0];
    let red = color_linear(225, 29, 72);
    let mut specs = Vec::new();
    let m = &track.markings;

    for ts in &m.traffic_signs {
        let c = Vec2::new(ts.x_m as f32, ts.y_m as f32);
        let key = if ts.kind.contains("pedestrian") {
            "traffic:warning_pedestrian"
        } else {
            "traffic:warning_bumpy"
        };
        let uv = atlas.uv(key);
        let size = 0.10;
        match ts.facing.as_str() {
            "north" => {
                mesh.add_box(c, size, 0.010, 0.0, 0.070, 0.165, white, white);
                mesh.add_textured_quad(c + Vec2::new(0.0, 0.0058), Vec2::new(-1.0, 0.0), size, 0.070, 0.165, [0.0, 0.0, -1.0], uv, pure_white);
            }
            "west" => {
                mesh.add_box(c, 0.010, size, 0.0, 0.070, 0.165, white, white);
                mesh.add_textured_quad(c + Vec2::new(-0.0058, 0.0), Vec2::new(0.0, -1.0), size, 0.070, 0.165, [-1.0, 0.0, 0.0], uv, pure_white);
            }
            "east" => {
                mesh.add_box(c, 0.010, size, 0.0, 0.070, 0.165, white, white);
                mesh.add_textured_quad(c + Vec2::new(0.0058, 0.0), Vec2::new(0.0, 1.0), size, 0.070, 0.165, [1.0, 0.0, 0.0], uv, pure_white);
            }
            _ => {
                mesh.add_box(c, size, 0.010, 0.0, 0.070, 0.165, white, white);
                mesh.add_textured_quad(c + Vec2::new(0.0, -0.0058), Vec2::new(1.0, 0.0), size, 0.070, 0.165, [0.0, 0.0, 1.0], uv, pure_white);
            }
        }
        specs.push(BillboardSpec { center: c, width: size, y0: 0.070, y1: 0.165, uv, tint: pure_white });
    }

    for sm in &m.sign_markers {
        let c = Vec2::new(sm.x_m as f32, sm.y_m as f32);
        let yaw = sm.yaw_rad as f32;
        if sm.kind.contains("red") {
            mesh.add_box(c, 0.095, 0.012, yaw, 0.075, 0.160, red, red);
            specs.push(BillboardSpec { center: c, width: 0.095, y0: 0.075, y1: 0.160, uv: atlas.uv("white"), tint: red });
        } else if qr_boards.is_none() {
            // Default single FRS-1 timing hint board (used when no multi-board override is set).
            let uv = atlas.uv("hint");
            mesh.add_box(c, 0.18, 0.012, yaw, 0.075, 0.285, white, white);
            let (s, co) = yaw.sin_cos();
            mesh.add_textured_quad(c + Vec2::new(s, -co) * 0.0068, Vec2::new(co, s), 0.18, 0.075, 0.285, [s, 0.0, co], uv, pure_white);
            specs.push(BillboardSpec { center: c, width: 0.18, y0: 0.075, y1: 0.285, uv, tint: pure_white });
        }
    }
    if let Some(boards) = qr_boards {
        const KEYS: [&str; 4] = ["hint:0", "hint:1", "hint:2", "hint:3"];
        for b in boards {
            let slot = b.slot.min(3);
            let uv = atlas.uv(KEYS[slot]);
            let c = Vec2::new(b.x_m, b.y_m);
            let yaw = b.yaw_rad;
            mesh.add_box(c, 0.18, 0.012, yaw, 0.075, 0.285, white, white);
            let (s, co) = yaw.sin_cos();
            mesh.add_textured_quad(c + Vec2::new(s, -co) * 0.0068, Vec2::new(co, s), 0.18, 0.075, 0.285, [s, 0.0, co], uv, pure_white);
            specs.push(BillboardSpec { center: c, width: 0.18, y0: 0.075, y1: 0.285, uv, tint: pure_white });
        }
    }
    (mesh, specs)
}

/// Re-orients billboard boards toward the FPV camera eye (in Y-up 3D coordinates).
pub fn build_billboards(specs: &[BillboardSpec], arena_h: f32, eye: [f32; 3]) -> Mesh {
    let mut mesh = Mesh::with_height(arena_h);
    let cam = Vec2::new(eye[0], arena_h - eye[2]);
    for spec in specs {
        let mut dir = cam - spec.center;
        dir = dir.normalize_or_zero();
        if dir.length_squared() < 0.5 {
            dir = Vec2::new(0.0, -1.0);
        }
        let right = Vec2::new(-dir.y, dir.x);
        let normal = [dir.x, 0.0, -dir.y];
        mesh.add_textured_quad(
            spec.center + dir * 0.0068,
            right,
            spec.width,
            spec.y0,
            spec.y1,
            normal,
            spec.uv,
            spec.tint,
        );
    }
    mesh
}

/// Soft translucent fog curtains over the fog straight (Three.js fogCloudGroup).
/// Drawn after opaque geometry with depth-write disabled, in both global and FPV views.
pub fn build_fog_clouds(track: &Track, atlas: &Atlas) -> Mesh {
    let h = if track.arena.inner_height_m > 0.1 {
        track.arena.inner_height_m as f32
    } else {
        ARENA_HEIGHT_DEFAULT
    };
    let mut mesh = Mesh::with_height(h);
    mesh.white_uv = atlas.white_uv();
    let Some(zone) = track.zone_hints.iter().find(|z| z.id == "zone_1_fog") else {
        return mesh;
    };
    let [x0, y0, x1, y1] = zone.rect_m.map(|v| v as f32);
    let len_x = x1 - x0;
    if len_x <= 0.05 {
        return mesh;
    }
    let cx = 0.5 * (x0 + x1);
    let cy = 0.5 * (y0 + y1);
    let y_min = y0.max(2.04);
    let y_max = y1.min(2.36);
    let wall_h = 0.145_f32;
    let base = 0.015_f32;
    let top = base + wall_h;
    let uv = atlas.uv("fog_wall");

    // The legacy scene uses 0.24 / 0.16 opacity, but its PBR/FogExp2 pipeline renders the
    // curtains much darker up close. These calibrated values reproduce the legacy FPV
    // fog-score / in_fog decisions with our brighter lighting rig.
    let mut curtain = color_linear(238, 244, 248);
    curtain[3] = 0.08;
    let mut slice = color_linear(241, 246, 250);
    slice[3] = 0.055;

    // Layered curtains spanning the fog straight (facing south/north).
    let layers = 6;
    for i in 0..layers {
        let t = i as f32 / (layers - 1) as f32;
        let fy = y_min + (y_max - y_min) * t;
        mesh.add_textured_quad(
            Vec2::new(cx, fy),
            Vec2::new(1.0, 0.0),
            len_x,
            base,
            top,
            [0.0, 0.0, 1.0],
            uv,
            curtain,
        );
    }
    // Cross-sectional mist slices visible head-on when approaching the fog tunnel.
    let slices = 7;
    let slice_w = (y_max - y_min) + 0.08;
    for i in 0..slices {
        let t = i as f32 / (slices - 1) as f32;
        let fx = x0 + 0.05 + t * (len_x - 0.10);
        mesh.add_textured_quad(
            Vec2::new(fx, cy),
            Vec2::new(0.0, 1.0),
            slice_w,
            base,
            top,
            [1.0, 0.0, 0.0],
            uv,
            slice,
        );
    }
    mesh
}

/// Planned demo route preview (blue translucent floor line, global view only).
pub fn build_demo_route(payload: &TrackPayload, arena_h: f32) -> Mesh {
    let mut mesh = Mesh::with_height(arena_h);
    let mut color = color_linear(56, 189, 248);
    color[3] = 0.55;
    for pair in payload.demo_route.windows(2) {
        let a = Vec2::new(pair[0].x as f32, pair[0].y as f32);
        let b = Vec2::new(pair[1].x as f32, pair[1].y as f32);
        mesh.add_beam(a, b, 0.0065, 0.006, color);
    }
    mesh
}

/// Live vehicle trail: green floor segments through recorded rear-axle positions.
pub fn build_trail(points: &[(f32, f32)], arena_h: f32) -> Mesh {
    let mut mesh = Mesh::with_height(arena_h);
    let color = color_linear(16, 185, 129);
    for pair in points.windows(2) {
        let a = Vec2::new(pair[0].0, pair[0].1);
        let b = Vec2::new(pair[1].0, pair[1].1);
        mesh.add_beam(a, b, 0.0085, 0.008, color);
    }
    mesh
}

/// 15-beam ToF range fan at bumper height (global view only, unaffected by fog).
pub fn build_tof_fan(frame: &Frame, arena_h: f32) -> Mesh {
    let mut mesh = Mesh::with_height(arena_h);
    if frame.tof_ranges_m.len() != 15 {
        return mesh;
    }
    let center = Vec2::new(frame.x_m as f32, frame.y_m as f32);
    let yaw = frame.yaw_rad as f32;
    let (s, co) = yaw.sin_cos();
    let origin = center + Vec2::new(co * 0.24, s * 0.24);
    let half_fov = 28_f32.to_radians();
    for (i, range) in frame.tof_ranges_m.iter().enumerate() {
        let d = (*range as f32).max(0.0);
        let frac = i as f32 / 14.0;
        let ang = yaw - half_fov + frac * 2.0 * half_fov;
        let (sa, ca) = ang.sin_cos();
        let end = origin + Vec2::new(ca, sa) * d;
        let mut color = if d < 0.35 {
            color_linear(239, 68, 68)
        } else if d < 1.15 {
            color_linear(249, 115, 22)
        } else {
            color_linear(56, 189, 248)
        };
        color[3] = if d < 0.35 { 0.92 } else if d < 1.15 { 0.85 } else { 0.30 };
        mesh.add_beam(origin, end, 0.045, 0.005, color);
    }
    mesh
}

/// Builds per-frame actors. The car is only included in the global view: the FPV
/// camera in the Three.js reference excludes the car model (LAYER_WORLD vs LAYER_GLOBAL_ONLY).
pub fn build_dynamic(frame: &Frame, arena_h: f32, include_car: bool) -> Mesh {
    let mut mesh = Mesh::with_height(arena_h);
    let body = color_linear(16, 185, 129);
    let body_side = color_linear(5, 150, 105);
    let dark = color_linear(15, 23, 42);
    let c = Vec2::new(frame.x_m as f32, frame.y_m as f32);
    let yaw = frame.yaw_rad as f32;
    let (s, co) = yaw.sin_cos();
    let local = |fx: f32, lat: f32| c + Vec2::new(co * fx - s * lat, s * fx + co * lat);

    if include_car {
        let heave = frame.bump_heave_m as f32;
        let pitch = (frame.bump_pitch_deg as f32).to_radians().clamp(-0.14, 0.14);
        let roll = (frame.bump_roll_deg as f32).to_radians().clamp(-0.14, 0.14);

        let origin_g = Vec3::new(c.x, 0.0, arena_h - c.y);
        let base_fwd = Vec3::new(co, 0.0, -s);
        let base_right = Vec3::new(s, 0.0, co);
        let base_up = Vec3::Y;

        // Articulated body frame (clamped so roof LEDs never exceed 0.152 m in tests).
        let (sp, cp) = pitch.sin_cos();
        let (sr, cr) = roll.sin_cos();
        let body_fwd = (base_fwd * cp + base_up * sp).normalize_or_zero();
        let up_p = base_up * cp - base_fwd * sp;
        let body_up = (up_p * cr + base_right * sr).normalize_or_zero();
        let body_right = (base_right * cr - up_p * sr).normalize_or_zero();
        let body_origin = origin_g + Vec3::new(0.0, heave.clamp(-0.008, 0.008), 0.0);

        let carbon = color_linear(26, 32, 44);
        let alloy = color_linear(148, 163, 184);
        let dark_metal = color_linear(51, 65, 85);
        let pcb_green = color_linear(13, 92, 68);
        let lipo_blue = color_linear(37, 99, 235);
        let tire_col = color_linear(22, 26, 34);
        let rim_col = color_linear(156, 168, 184);
        let hub_col = color_linear(30, 41, 59);
        let led_red = color_linear(255, 34, 68);
        let headlight = color_linear(248, 250, 225);
        let taillight = if frame.v_mps < -0.02 {
            color_linear(248, 250, 252)
        } else if frame.v_mps <= 0.02 {
            color_linear(255, 50, 50)
        } else {
            color_linear(185, 28, 28)
        };

        // 1. Carbon lower chassis deck & sculpted emerald-teal upper shell.
        mesh.add_local_box(body_origin, body_fwd, body_up, body_right, Vec3::new(0.095, 0.022, 0.0), Vec3::new(0.285, 0.008, 0.172), carbon, carbon);
        mesh.add_local_box(body_origin, body_fwd, body_up, body_right, Vec3::new(0.090, 0.044, 0.0), Vec3::new(0.236, 0.036, 0.156), body, body_side);
        // Tapered nose fairing & rear deck lip.
        mesh.add_local_box(body_origin, body_fwd, body_up, body_right, Vec3::new(0.214, 0.038, 0.0), Vec3::new(0.042, 0.024, 0.132), body, body_side);
        mesh.add_local_box(body_origin, body_fwd, body_up, body_right, Vec3::new(-0.032, 0.056, 0.0), Vec3::new(0.024, 0.022, 0.162), carbon, dark_metal);

        // 2. Loongson 2K0300 mainboard PCB, heatsink & 3S LiPo battery pack.
        mesh.add_local_box(body_origin, body_fwd, body_up, body_right, Vec3::new(0.115, 0.064, 0.0), Vec3::new(0.090, 0.004, 0.068), pcb_green, pcb_green);
        mesh.add_local_box(body_origin, body_fwd, body_up, body_right, Vec3::new(0.118, 0.071, 0.0), Vec3::new(0.028, 0.010, 0.028), alloy, dark_metal);
        mesh.add_local_box(body_origin, body_fwd, body_up, body_right, Vec3::new(0.030, 0.068, 0.0), Vec3::new(0.064, 0.014, 0.044), lipo_blue, dark_metal);

        // 3. Suspension arms & steering tie-rod.
        for fx in [0.0_f32, 0.190] {
            mesh.add_local_box(body_origin, body_fwd, body_up, body_right, Vec3::new(fx, 0.024, 0.0), Vec3::new(0.014, 0.008, 0.172), dark_metal, dark_metal);
        }
        mesh.add_local_box(body_origin, body_fwd, body_up, body_right, Vec3::new(0.168, 0.024, 0.0), Vec3::new(0.006, 0.006, 0.160), alloy, alloy);

        // 4. Dual horizontal cylindrical rear BLDC motor cans & gearbox housings.
        for z_off in [-0.048_f32, 0.048] {
            mesh.add_local_cyl(body_origin, body_fwd, body_up, body_right, Vec3::new(0.0, 0.032, z_off), 0.015, 0.015, 0.038, 12, alloy, dark_metal);
        }

        // 5. Front bumper, ToF optical module, headlights & taillights.
        mesh.add_local_box(body_origin, body_fwd, body_up, body_right, Vec3::new(0.238, 0.025, 0.0), Vec3::new(0.012, 0.016, 0.184), carbon, carbon);
        mesh.add_local_box(body_origin, body_fwd, body_up, body_right, Vec3::new(0.244, 0.039, 0.0), Vec3::new(0.008, 0.010, 0.036), color_linear(56, 189, 248), dark);
        for z_off in [-0.062_f32, 0.062] {
            mesh.add_local_box(body_origin, body_fwd, body_up, body_right, Vec3::new(0.236, 0.040, z_off), Vec3::new(0.006, 0.008, 0.020), headlight, headlight);
            mesh.add_local_box(body_origin, body_fwd, body_up, body_right, Vec3::new(-0.044, 0.048, z_off), Vec3::new(0.006, 0.008, 0.022), taillight, taillight);
        }

        // 6. Precision FPV camera housing & lens barrel at (0.145, 0.105) + mast + IR marker board (<=0.152 m).
        mesh.add_local_cyl(body_origin, body_fwd, body_right, body_up, Vec3::new(0.075, 0.0, 0.099), 0.007, 0.007, 0.076, 12, alloy, alloy);
        mesh.add_local_box(body_origin, body_fwd, body_up, body_right, Vec3::new(0.140, 0.104, 0.0), Vec3::new(0.024, 0.024, 0.028), carbon, dark_metal);
        mesh.add_local_cyl(body_origin, body_right, body_up, body_fwd, Vec3::new(0.0, 0.104, 0.155), 0.009, 0.009, 0.016, 12, dark, alloy);
        mesh.add_local_box(body_origin, body_fwd, body_up, body_right, Vec3::new(0.075, 0.140, 0.0), Vec3::new(0.078, 0.005, 0.078), dark, dark);
        for (fx, z_off) in [(0.047_f32, 0.028_f32), (0.103, 0.028), (0.047, -0.028), (0.093, -0.022)] {
            mesh.add_local_cyl(body_origin, body_fwd, body_right, body_up, Vec3::new(fx, z_off, 0.145), 0.006, 0.006, 0.007, 10, led_red, led_red);
        }

        // 7. Four smooth 16-segment cylindrical wheels grounded at y=0.030m with dynamic Ackermann steer.
        let fl_rad = (frame.steer_fl_deg as f32).to_radians();
        let fr_rad = (frame.steer_fr_deg as f32).to_radians();
        let wheels = [
            (0.0_f32, 0.093_f32, 0.0_f32),   // RL
            (0.0, -0.093, 0.0),              // RR
            (0.190, 0.093, fl_rad),          // FL
            (0.190, -0.093, fr_rad),         // FR
        ];
        for (fx, z_right, st) in wheels {
            let (ws, wc) = st.sin_cos();
            let w_fwd = (base_fwd * wc - base_right * ws).normalize_or_zero();
            let w_right = (base_right * wc + base_fwd * ws).normalize_or_zero();
            let w_center = origin_g + base_fwd * fx + base_right * z_right + Vec3::new(0.0, 0.030, 0.0);
            mesh.add_local_cyl(w_center, w_fwd, base_up, w_right, Vec3::ZERO, 0.030, 0.030, 0.028, 16, rim_col, tire_col);
            mesh.add_local_cyl(w_center, w_fwd, base_up, w_right, Vec3::ZERO, 0.011, 0.011, 0.030, 12, hub_col, hub_col);
        }
    }

    if frame.pedestrian_x_m > 0.0 && frame.pedestrian_y_m > 0.0 {
        // Dimensions & orange vest color (222, 99, 52) remain calibrated for FPV VisionPerception.
        let p = Vec2::new(frame.pedestrian_x_m as f32, frame.pedestrian_y_m as f32);
        let legs = color_linear(30, 58, 95);
        let shoes = color_linear(22, 26, 34);
        let vest = color_linear(222, 99, 52);
        let vest_side = color_linear(205, 86, 42);
        let skin = color_linear(252, 214, 168);
        let white = color_linear(226, 232, 240);
        let cap = color_linear(38, 48, 66);

        let stride = if frame.pedestrian_state == "crossing" {
            ((frame.time_s as f32) * 8.0).sin() * 0.008
        } else {
            0.0
        };
        // Shoes & smooth cylindrical legs.
        for (sign, off) in [(-1.0_f32, stride), (1.0, -stride)] {
            let lp = p + Vec2::new(off, sign * 0.012);
            mesh.add_box(lp + Vec2::new(-0.003, 0.0), 0.022, 0.015, 0.0, 0.0, 0.008, shoes, shoes);
            mesh.add_cylinder_y(lp, 0.008, 0.008, 0.008, 0.057, 12, legs, legs);
        }
        // Safety vest torso + reflective stripe.
        mesh.add_box(p, 0.026, 0.044, 0.0, 0.057, 0.119, vest, vest_side);
        mesh.add_box(p, 0.028, 0.046, 0.0, 0.075, 0.085, white, white);
        // Swinging arms & neck.
        for (sign, off) in [(-1.0_f32, -stride), (1.0, stride)] {
            let ap = p + Vec2::new(off * 0.8, sign * 0.027);
            mesh.add_cylinder_y(ap, 0.006, 0.006, 0.068, 0.114, 10, vest_side, vest_side);
            mesh.add_uv_sphere(ap, 0.064, 0.0055, 0.0055, 0.0055, 8, 5, skin);
        }
        mesh.add_cylinder_y(p, 0.007, 0.007, 0.118, 0.126, 10, skin, skin);
        // Smooth UV-sphere head (top <= 0.159 m) + dark cap visor.
        mesh.add_uv_sphere(p, 0.140, 0.0185, 0.0185, 0.0185, 16, 10, skin);
        mesh.add_cylinder_y(p, 0.019, 0.016, 0.149, 0.158, 16, cap, cap);
        mesh.add_box(p + Vec2::new(-0.016, 0.0), 0.016, 0.028, 0.0, 0.147, 0.150, cap, cap);
    }
    // Fog-straight pylons: 24-segment smooth cylindrical columns with weighted base & beveled cap.
    let cyl_top = color_linear(100, 116, 139);
    let cyl_side = color_linear(30, 41, 59);
    let cyl_base = color_linear(18, 24, 34);
    for obs in &frame.fog_obstacles {
        let c = Vec2::new(obs.x_m as f32, obs.y_m as f32);
        let r = (obs.radius_m as f32).max(0.025);
        let h_obs = (obs.height_m as f32).max(0.05);
        mesh.add_cylinder_y(c, r * 1.08, r * 1.04, 0.0, 0.008, 24, cyl_base, cyl_base);
        mesh.add_cylinder_y(c, r, r, 0.008, (h_obs - 0.008).max(0.02), 24, cyl_top, cyl_side);
        mesh.add_cylinder_y(c, r, r * 0.88, (h_obs - 0.008).max(0.02), h_obs, 24, cyl_top, cyl_top);
    }
    // ToF near-range indicator: small cyan marker at the bumper (global view only).
    if include_car && frame.tof_min_range_m < 1.15 && frame.tof_min_range_m > 0.0 {
        mesh.add_box(local(0.24, 0.0), 0.02, 0.04, yaw, 0.04, 0.052, color_linear(56, 189, 248), color_linear(56, 189, 248));
    }
    mesh
}

/// Optional ground zone hints and FRS-1 hint-board STOP_BOX outline (global view only).
pub fn build_zone_overlays(track: &Track, stop_box: Option<[f32; 4]>, arena_h: f32) -> Mesh {
    let mut mesh = Mesh::with_height(arena_h);
    let draw_rect_border = |mesh: &mut Mesh, rect: [f32; 4], fill_y: f32, border_y: f32, border_w: f32, color: [f32; 4]| {
        let [x0, y0, x1, y1] = rect;
        if x1 <= x0 || y1 <= y0 {
            return;
        }
        let mut fill = color;
        fill[3] = 0.14;
        mesh.add_rect_axis(x0, x1, y0, y1, fill_y, fill);
        let mut line = color;
        line[3] = 0.85;
        let bl = Vec2::new(x0, y0);
        let br = Vec2::new(x1, y0);
        let tr = Vec2::new(x1, y1);
        let tl = Vec2::new(x0, y1);
        mesh.add_beam(bl, br, border_y, border_w, line);
        mesh.add_beam(br, tr, border_y, border_w, line);
        mesh.add_beam(tr, tl, border_y, border_w, line);
        mesh.add_beam(tl, bl, border_y, border_w, line);
    };

    for zh in &track.zone_hints {
        let c = if zh.color.trim_start_matches('#').len() >= 6 {
            hex_linear(&zh.color)
        } else {
            color_linear(56, 189, 248)
        };
        draw_rect_border(&mut mesh, zh.rect_m.map(|v| v as f32), 0.0052, 0.0072, 0.012, c);
    }
    if let Some(sb) = stop_box {
        draw_rect_border(&mut mesh, sb, 0.0056, 0.0080, 0.015, color_linear(251, 191, 36));
    }
    mesh
}

/// Optional vehicle OBB outline from `frame.obb_2d` (green when safe, red on hit/oob).
pub fn build_vehicle_obb(frame: &Frame, arena_h: f32) -> Mesh {
    let mut mesh = Mesh::with_height(arena_h);
    if frame.obb_2d.len() < 4 {
        return mesh;
    }
    let danger = frame.obstacle_hit || frame.pedestrian_hit || !frame.in_bounds;
    let mut color = if danger {
        color_linear(248, 113, 113)
    } else if frame.traction_limited {
        color_linear(251, 191, 36)
    } else {
        color_linear(52, 211, 153)
    };
    color[3] = 0.92;
    for i in 0..frame.obb_2d.len() {
        let p0 = frame.obb_2d[i];
        let p1 = frame.obb_2d[(i + 1) % frame.obb_2d.len()];
        mesh.add_beam(
            Vec2::new(p0.0 as f32, p0.1 as f32),
            Vec2::new(p1.0 as f32, p1.1 as f32),
            0.011,
            0.010,
            color,
        );
    }
    mesh
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{Arena, Frame, Track, ZoneHint};

    #[test]
    fn hex_colors_are_converted_to_linear_space() {
        let white = hex_linear("#ffffff");
        assert!((white[0] - 1.0).abs() < 1e-5);
        let black = hex_linear("#000000");
        assert_eq!(black[0], 0.0);
        let invalid = color_linear(255, 255, 255);
        assert!((invalid[1] - 1.0).abs() < 1e-5);
    }


    #[test]
    fn fog_clouds_build_six_curtains_and_seven_slices() {
        let atlas = Atlas::build(None);
        let track = Track {
            arena: Arena {
                inner_width_m: 3.2,
                inner_height_m: 2.4,
                ..Default::default()
            },
            zone_hints: vec![ZoneHint {
                id: "zone_1_fog".into(),
                rect_m: [0.95, 2.02, 2.15, 2.38],
                color: "#e2e8f0".into(),
            }],
            ..Default::default()
        };
        let fog = build_fog_clouds(&track, &atlas);
        assert_eq!(fog.vertices.len(), 13 * 4);
        assert_eq!(fog.indices.len(), 13 * 6);
        let empty = build_fog_clouds(&Track::default(), &atlas);
        assert!(empty.indices.is_empty());
    }

    #[test]
    fn static_scene_contains_arena_and_dynamic_scene_contains_car() {
        let track = Track {
            track_id: "test".into(),
            arena: Arena {
                inner_width_m: 3.2,
                inner_height_m: 2.4,
                yellow_border_width_m: 0.05,
                ..Default::default()
            },
            ..Default::default()
        };
        let atlas = Atlas::build(None);
        let (signs, specs) = build_sign_layer(&track, &atlas);
        let payload = TrackPayload { track, demo_route: Vec::new() };
        let static_mesh = build_static(&payload, &atlas);
        assert!(!static_mesh.indices.is_empty());
        assert_eq!(static_mesh.arena_h, 2.4);
        // The minimal test track has no signs, so the sign layer is empty unless specs exist.
        if !specs.is_empty() {
            assert!(!signs.indices.is_empty());
            let fpv_signs = build_billboards(&specs, 2.4, [3.2, 0.105, 2.4]);
            assert_eq!(fpv_signs.indices.len(), specs.len() * 6);
        }

        let frame = Frame {
            x_m: 1.0,
            y_m: 1.2,
            yaw_rad: 0.3,
            pedestrian_x_m: 0.4,
            pedestrian_y_m: 1.3,
            ..Default::default()
        };
        let dynamic_mesh = build_dynamic(&frame, 2.4, true);
        let fpv_mesh = build_dynamic(&frame, 2.4, false);
        assert!(!dynamic_mesh.indices.is_empty());
        assert!(dynamic_mesh.vertices.len() > 300);
        assert!(fpv_mesh.vertices.len() < dynamic_mesh.vertices.len());
        let min_y = dynamic_mesh.vertices.iter().map(|v| v.pos[1]).fold(f32::MAX, f32::min);
        let max_y = dynamic_mesh.vertices.iter().map(|v| v.pos[1]).fold(f32::MIN, f32::max);
        assert!(min_y >= -0.01 && max_y <= 0.16);
    }

    #[test]
    fn zone_overlays_and_obb_build_expected_geometry() {
        let track = Track {
            arena: Arena { inner_width_m: 3.2, inner_height_m: 2.4, ..Default::default() },
            zone_hints: vec![ZoneHint {
                id: "z1".into(),
                rect_m: [0.5, 0.5, 1.0, 1.0],
                color: "#38bdf8".into(),
            }],
            ..Default::default()
        };
        let zones = build_zone_overlays(&track, Some([0.62, 0.05, 0.96, 0.36]), 2.4);
        // Each rect has 1 fill quad + 4 border quads = 5 quads = 30 indices.
        assert_eq!(zones.indices.len(), 2 * 30);

        let frame = Frame {
            obb_2d: vec![(0.0, 0.0), (0.3, 0.0), (0.3, 0.2), (0.0, 0.2)],
            in_bounds: true,
            ..Default::default()
        };
        let obb = build_vehicle_obb(&frame, 2.4);
        assert_eq!(obb.indices.len(), 4 * 6);
    }

    #[test]
    fn multi_qr_boards_build_posts_and_billboards() {
        let atlas = Atlas::build(None);
        let track = Track {
            arena: Arena { inner_width_m: 3.2, inner_height_m: 2.4, ..Default::default() },
            ..Default::default()
        };
        let specs = [
            QrBoardRenderSpec { slot: 0, x_m: 0.88, y_m: 0.04, yaw_rad: 0.78 },
            QrBoardRenderSpec { slot: 1, x_m: 0.44, y_m: 1.56, yaw_rad: 0.0 },
        ];
        let posts = build_qr_posts(&track, Some(&specs));
        let (signs, billboards) = build_sign_layer_with_qr(&track, &atlas, Some(&specs));
        assert!(!posts.indices.is_empty());
        assert!(!signs.indices.is_empty());
        assert_eq!(billboards.len(), 2);
        assert_ne!(billboards[0].uv.u0, billboards[1].uv.u0);
    }
}
