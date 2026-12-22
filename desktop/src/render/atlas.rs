//! Procedural texture atlas for signs, QR placeholder graphics and surface grids.
//! Mirrors the CanvasTexture generators in the legacy Three.js scene without a web runtime.

use std::collections::HashMap;

use ab_glyph::{Font, FontVec, PxScale, ScaleFont};

pub const ATLAS_W: u32 = 1024;
pub const ATLAS_H: u32 = 512;

#[derive(Clone, Copy, Debug)]
pub struct UvRect {
    pub u0: f32,
    pub v0: f32,
    pub u1: f32,
    pub v1: f32,
}

pub struct Atlas {
    pub pixels: Vec<u8>,
    pub width: u32,
    pub height: u32,
    entries: HashMap<&'static str, UvRect>,
}

impl Atlas {
    pub fn build(font_bytes: Option<&[u8]>) -> Self {
        Self::build_with_hint(font_bytes, None)
    }

    /// Builds the shared atlas and, when supplied, paints the FRS-1 hint matrix into the
    /// 256x256 `hint` cell at (0, 256). A blank cell encodes a plain QR-style placeholder.
    pub fn build_with_hint(font_bytes: Option<&[u8]>, hint: Option<&[Vec<u8>]>) -> Self {
        Self::build_scene(font_bytes, hint, None)
    }

    /// Builds the atlas with optional FRS-1 hint matrix and optional shuffled bay labels
    /// (physical west-to-east slots 0..3; defaults are the original "1", "4", "2", "3").
    pub fn build_scene(font_bytes: Option<&[u8]>, hint: Option<&[Vec<u8>]>, bay_labels: Option<&[String]>) -> Self {
        let hints = [hint, None, None, None];
        Self::build_scene_multi(font_bytes, &hints, bay_labels)
    }

    /// Builds the atlas with up to 4 independent 256x256 FRS-1 QR hint slots along the bottom row.
    pub fn build_scene_multi(
        font_bytes: Option<&[u8]>,
        hints: &[Option<&[Vec<u8>]>],
        bay_labels: Option<&[String]>,
    ) -> Self {
        let mut canvas = Canvas::new(ATLAS_W, ATLAS_H);
        let mut entries = HashMap::new();

        let mut register = |key: &'static str, x: u32, y: u32, w: u32, h: u32| {
            canvas.white_rect(x, y, w, h);
            entries.insert(
                key,
                UvRect {
                    u0: (x as f32 + 0.5) / ATLAS_W as f32,
                    v0: (y as f32 + 0.5) / ATLAS_H as f32,
                    u1: (x as f32 + w as f32 - 0.5) / ATLAS_W as f32,
                    v1: (y as f32 + h as f32 - 0.5) / ATLAS_H as f32,
                },
            );
        };

        register("white", 0, 0, 128, 128);
        register("bay:slot0", 128, 0, 128, 128);
        register("bay:slot1", 256, 0, 128, 128);
        register("bay:slot2", 384, 0, 128, 128);
        register("bay:slot3", 512, 0, 128, 128);
        register("side:AB", 640, 0, 128, 128);
        register("qr", 768, 0, 128, 128);
        register("traffic:warning_pedestrian", 896, 0, 128, 128);
        register("traffic:warning_bumpy", 0, 128, 128, 128);
        register("bumpy", 128, 128, 256, 128);
        register("fog_wall", 384, 128, 256, 128);
        register("hint", 0, 256, 256, 256);
        register("hint:0", 0, 256, 256, 256);
        register("hint:1", 256, 256, 256, 256);
        register("hint:2", 512, 256, 256, 256);
        register("hint:3", 768, 256, 256, 256);

        let font = font_bytes.and_then(|bytes| FontVec::try_from_vec_and_index(bytes.to_vec(), 0).ok());

        let defaults = ["1", "4", "2", "3"];
        for (slot, key) in ["bay:slot0", "bay:slot1", "bay:slot2", "bay:slot3"].iter().enumerate() {
            let label = bay_labels
                .and_then(|labels| labels.get(slot))
                .map(String::as_str)
                .unwrap_or(defaults[slot]);
            let (x, y) = entry_origin(&entries, key);
            draw_sign_base(&mut canvas, x, y);
            if let Some(f) = &font {
                canvas.text_centered(x, y, 128, 128, label, 78.0, f, [15, 23, 42, 255], 52.0);
            }
        }
        let (x, y) = entry_origin(&entries, "side:AB");
        draw_sign_base(&mut canvas, x, y);
        if let Some(f) = &font {
            canvas.text_centered(x, y, 128, 128, "A B", 56.0, f, [15, 23, 42, 255], 52.0);
        }
        let (x, y) = entry_origin(&entries, "qr");
        draw_qr(&mut canvas, x, y);
        let (x, y) = entry_origin(&entries, "traffic:warning_pedestrian");
        draw_warning_triangle(&mut canvas, x, y, true);
        let (x, y) = entry_origin(&entries, "traffic:warning_bumpy");
        draw_warning_triangle(&mut canvas, x, y, false);
        let (x, y) = entry_origin(&entries, "bumpy");
        draw_bumpy(&mut canvas, x, y);
        let (x, y) = entry_origin(&entries, "fog_wall");
        draw_fog_wall(&mut canvas, x, y);
        for (slot, key) in ["hint:0", "hint:1", "hint:2", "hint:3"].iter().enumerate() {
            let (hx, hy) = entry_origin(&entries, key);
            let mat = hints.get(slot).copied().flatten();
            draw_hint(&mut canvas, hx, hy, mat);
        }

        Self { pixels: canvas.pixels, width: ATLAS_W, height: ATLAS_H, entries }
    }

    pub fn white_uv(&self) -> [f32; 2] {
        [0.5 / ATLAS_W as f32, 0.5 / ATLAS_H as f32]
    }

    pub fn uv(&self, key: &str) -> UvRect {
        self.entries.get(key).copied().unwrap_or(UvRect {
            u0: 0.5 / ATLAS_W as f32,
            v0: 0.5 / ATLAS_H as f32,
            u1: 0.5 / ATLAS_W as f32,
            v1: 0.5 / ATLAS_H as f32,
        })
    }
}

fn entry_origin(entries: &HashMap<&'static str, UvRect>, key: &str) -> (u32, u32) {
    let uv = entries.get(key).copied().unwrap_or(UvRect { u0: 0.0, v0: 0.0, u1: 0.0, v1: 0.0 });
    let x = (uv.u0 * ATLAS_W as f32 - 0.5).round() as u32;
    let y = (uv.v0 * ATLAS_H as f32 - 0.5).round() as u32;
    (x, y)
}

struct Canvas {
    pixels: Vec<u8>,
    width: u32,
    height: u32,
}

impl Canvas {
    fn new(width: u32, height: u32) -> Self {
        Self { pixels: vec![255; (width * height * 4) as usize], width, height }
    }

    fn white_rect(&mut self, x: u32, y: u32, w: u32, h: u32) {
        for py in y..(y + h).min(self.height) {
            for px in x..(x + w).min(self.width) {
                self.set(px, py, [255, 255, 255, 255]);
            }
        }
    }

    fn write_rgba(&mut self, x: u32, y: u32, c: [u8; 4]) {
        if x >= self.width || y >= self.height {
            return;
        }
        let i = ((y * self.width + x) * 4) as usize;
        self.pixels[i..i + 4].copy_from_slice(&c);
    }

    fn set(&mut self, x: u32, y: u32, c: [u8; 4]) {
        if x >= self.width || y >= self.height {
            return;
        }
        let i = ((y * self.width + x) * 4) as usize;
        self.pixels[i..i + 4].copy_from_slice(&c);
    }

    fn blend(&mut self, x: i32, y: i32, c: [u8; 4], coverage: f32) {
        if x < 0 || y < 0 || x >= self.width as i32 || y >= self.height as i32 {
            return;
        }
        let a = (c[3] as f32 / 255.0) * coverage.clamp(0.0, 1.0);
        if a <= 0.0 {
            return;
        }
        let i = ((y as u32 * self.width + x as u32) * 4) as usize;
        for k in 0..3 {
            let dst = self.pixels[i + k] as f32;
            let src = c[k] as f32;
            self.pixels[i + k] = (dst * (1.0 - a) + src * a).round() as u8;
        }
        self.pixels[i + 3] = 255;
    }

    fn fill_rect(&mut self, x: i32, y: i32, w: i32, h: i32, c: [u8; 4]) {
        for py in y..(y + h) {
            for px in x..(x + w) {
                self.blend(px, py, c, 1.0);
            }
        }
    }

    fn fill_round_rect(&mut self, x: i32, y: i32, w: i32, h: i32, radius: i32, c: [u8; 4]) {
        for py in y..(y + h) {
            for px in x..(x + w) {
                let cx = px.clamp(x + radius, x + w - radius - 1);
                let cy = py.clamp(y + radius, y + h - radius - 1);
                let dx = (px - cx) as f32;
                let dy = (py - cy) as f32;
                if dx * dx + dy * dy <= (radius as f32 + 0.5).powi(2) {
                    self.blend(px, py, c, 1.0);
                }
            }
        }
    }

    fn fill_triangle(&mut self, a: (f32, f32), b: (f32, f32), c: (f32, f32), color: [u8; 4]) {
        let min_x = a.0.min(b.0).min(c.0).floor() as i32 - 1;
        let max_x = a.0.max(b.0).max(c.0).ceil() as i32 + 1;
        let min_y = a.1.min(b.1).min(c.1).floor() as i32 - 1;
        let max_y = a.1.max(b.1).max(c.1).ceil() as i32 + 1;
        let edge = |p: (f32, f32), q: (f32, f32), x: f32, y: f32| -> f32 {
            (q.0 - p.0) * (y - p.1) - (q.1 - p.1) * (x - p.0)
        };
        for y in min_y..=max_y {
            for x in min_x..=max_x {
                let p = (x as f32 + 0.5, y as f32 + 0.5);
                let w0 = edge(a, b, p.0, p.1);
                let w1 = edge(b, c, p.0, p.1);
                let w2 = edge(c, a, p.0, p.1);
                if (w0 >= 0.0 && w1 >= 0.0 && w2 >= 0.0) || (w0 <= 0.0 && w1 <= 0.0 && w2 <= 0.0) {
                    self.blend(x, y, color, 1.0);
                } else {
                    let min_d = w0.abs().min(w1.abs()).min(w2.abs());
                    let area = (edge(a, b, c.0, c.1)).abs().max(1.0);
                    let cov = (min_d / area).clamp(0.0, 1.0) * 1.5;
                    if cov > 0.08 {
                        self.blend(x, y, color, cov.min(1.0));
                    }
                }
            }
        }
    }

    fn stroke(&mut self, a: (f32, f32), b: (f32, f32), thickness: f32, color: [u8; 4]) {
        let min_x = a.0.min(b.0).floor() as i32 - thickness as i32 - 1;
        let max_x = a.0.max(b.0).ceil() as i32 + thickness as i32 + 1;
        let min_y = a.1.min(b.1).floor() as i32 - thickness as i32 - 1;
        let max_y = a.1.max(b.1).ceil() as i32 + thickness as i32 + 1;
        let dx = b.0 - a.0;
        let dy = b.1 - a.1;
        let len2 = (dx * dx + dy * dy).max(1e-5);
        let half = thickness * 0.5;
        for y in min_y..=max_y {
            for x in min_x..=max_x {
                let px = x as f32 + 0.5;
                let py = y as f32 + 0.5;
                let t = (((px - a.0) * dx + (py - a.1) * dy) / len2).clamp(0.0, 1.0);
                let cx = a.0 + t * dx;
                let cy = a.1 + t * dy;
                let dist = ((px - cx).powi(2) + (py - cy).powi(2)).sqrt();
                let cov = (half + 0.5 - dist).clamp(0.0, 1.0);
                if cov > 0.0 {
                    self.blend(x, y, color, cov);
                }
            }
        }
    }

    fn fill_circle(&mut self, cx: f32, cy: f32, r: f32, color: [u8; 4]) {
        let min_x = (cx - r).floor() as i32 - 1;
        let max_x = (cx + r).ceil() as i32 + 1;
        let min_y = (cy - r).floor() as i32 - 1;
        let max_y = (cy + r).ceil() as i32 + 1;
        for y in min_y..=max_y {
            for x in min_x..=max_x {
                let d = ((x as f32 + 0.5 - cx).powi(2) + (y as f32 + 0.5 - cy).powi(2)).sqrt();
                let cov = (r + 0.5 - d).clamp(0.0, 1.0);
                if cov > 0.0 {
                    self.blend(x, y, color, cov);
                }
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn text_centered(
        &mut self,
        cell_x: u32,
        cell_y: u32,
        cell_w: u32,
        _cell_h: u32,
        text: &str,
        size: f32,
        font: &FontVec,
        color: [u8; 4],
        center_y: f32,
    ) {
        let scale = PxScale::from(size);
        let scaled = font.as_scaled(scale);
        let advance = |ch: char| scaled.h_advance(scaled.scaled_glyph(ch).id);
        let width: f32 = text.chars().map(advance).sum();
        let mut x = (cell_w as f32 - width) * 0.5;
        let ascent = scaled.ascent();
        let descent = scaled.descent();
        // ab_glyph ascent > 0, descent < 0; text centre = baseline - (ascent + descent)/2.
        let baseline = center_y + (ascent + descent) * 0.5;
        for ch in text.chars() {
            let id = scaled.scaled_glyph(ch).id;
            let glyph = id.with_scale_and_position(scale, ab_glyph::point(x, baseline));
            if let Some(outlined) = font.outline_glyph(glyph) {
                let bounds = outlined.px_bounds();
                outlined.draw(|gx, gy, cov| {
                    let px = cell_x as i32 + bounds.min.x as i32 + gx as i32;
                    let py = cell_y as i32 + bounds.min.y as i32 + gy as i32;
                    self.blend(px, py, color, cov);
                });
            }
            x += advance(ch);
        }
    }
}

fn draw_sign_base(canvas: &mut Canvas, x: u32, y: u32) {
    canvas.white_rect(x, y, 128, 128);
    canvas.fill_round_rect(x as i32 + 14, y as i32 + 102, 100, 11, 5, [220, 38, 38, 255]);
}

fn draw_qr(canvas: &mut Canvas, x: u32, y: u32) {
    draw_sign_base(canvas, x, y);
    let dark = [15, 23, 42, 255];
    for r in 0..8 {
        for c in 0..8 {
            let is_finder = (r < 3 && c < 3) || (r < 3 && c > 4) || (r > 4 && c < 3);
            let bit = is_finder || ((r * 7 + c * 13 + r * c) % 3 == 0);
            if bit {
                canvas.fill_rect(x as i32 + 24 + c * 10, y as i32 + 14 + r * 10, 9, 9, dark);
            }
        }
    }
}

fn draw_warning_triangle(canvas: &mut Canvas, x: u32, y: u32, pedestrian: bool) {
    canvas.white_rect(x, y, 128, 128);
    let ox = x as f32;
    let oy = y as f32;
    let top = (ox + 64.0, oy + 14.0);
    let right = (ox + 116.0, oy + 108.0);
    let left = (ox + 12.0, oy + 108.0);
    let black = [15, 23, 42, 255];
    let yellow = [250, 204, 21, 255];
    canvas.fill_triangle(top, right, left, black);
    let mix = |a: (f32, f32), b: (f32, f32), t: f32| (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
    let inner_top = (top.0, top.1 + 12.0);
    let inner_right = mix(right, top, 0.09);
    let inner_left = mix(left, top, 0.09);
    let inner_right = (inner_right.0 - 2.0, inner_right.1 - 4.0);
    let inner_left = (inner_left.0 + 2.0, inner_left.1 - 4.0);
    canvas.fill_triangle(inner_top, inner_right, inner_left, yellow);

    if pedestrian {
        canvas.fill_circle(ox + 64.0, oy + 48.0, 7.0, black);
        let stroke = |a: (f32, f32), b: (f32, f32), canvas: &mut Canvas| {
            canvas.stroke((ox + a.0, oy + a.1), (ox + b.0, oy + b.1), 6.0, black);
        };
        stroke((64.0, 57.0), (62.0, 78.0), canvas);
        stroke((62.0, 78.0), (50.0, 96.0), canvas);
        stroke((62.0, 78.0), (76.0, 96.0), canvas);
        stroke((50.0, 68.0), (78.0, 66.0), canvas);
    } else {
        // Stylised double bump.
        canvas.fill_rect(x as i32 + 30, y as i32 + 88, 68, 6, black);
        for cx in [47.0_f32, 80.0] {
            canvas.fill_circle(ox + cx, oy + 88.0, 14.0, black);
            canvas.fill_circle(ox + cx, oy + 88.0, 5.0, yellow);
            canvas.fill_rect(x as i32 + (cx - 14.0) as i32, y as i32 + 88, 28, 12, black);
        }
        canvas.fill_rect(x as i32 + 28, y as i32 + 90, 72, 6, black);
    }
}

fn draw_bumpy(canvas: &mut Canvas, x: u32, y: u32) {
    canvas.fill_rect(x as i32, y as i32, 256, 128, [203, 213, 225, 255]);
    let line = [248, 250, 252, 255];
    for ix in (0..=256).step_by(16) {
        canvas.fill_rect(x as i32 + ix as i32, y as i32, 5, 128, line);
    }
    for iy in (0..=128).step_by(16) {
        canvas.fill_rect(x as i32, y as i32 + iy as i32, 256, 5, line);
    }
    let border = [148, 163, 184, 255];
    canvas.fill_rect(x as i32 + 1, y as i32 + 1, 254, 2, border);
    canvas.fill_rect(x as i32 + 1, y as i32 + 125, 254, 2, border);
    canvas.fill_rect(x as i32 + 1, y as i32 + 1, 2, 126, border);
    canvas.fill_rect(x as i32 + 253, y as i32 + 1, 2, 126, border);
}

/// 21x21 QR-style hint board. Modules are 8 px, quiet zone included, red stripe at bottom.
fn draw_hint(canvas: &mut Canvas, x0: u32, y0: u32, hint: Option<&[Vec<u8>]>) {
    canvas.white_rect(x0, y0, 256, 256);
    let black = [15, 23, 42, 255];
    let module = 8u32;
    let origin_x = x0 + (256 - 21 * module) / 2;
    let origin_y = y0 + (256 - 21 * module) / 2 - 4;
    if let Some(matrix) = hint {
        for (r, row) in matrix.iter().take(21).enumerate() {
            for (c, bit) in row.iter().take(21).enumerate() {
                if *bit != 0 {
                    canvas.fill_rect(
                        origin_x as i32 + (c as u32 * module) as i32,
                        origin_y as i32 + (r as u32 * module) as i32,
                        module as i32,
                        module as i32,
                        black,
                    );
                }
            }
        }
    } else {
        for r in 0..21u32 {
            for c in 0..21u32 {
                let finder = (r < 7 && c < 7) || (r < 7 && c > 13) || (r > 13 && c < 7);
                let bit = finder || ((r * 7 + c * 13) % 3 == 0);
                if bit {
                    canvas.fill_rect(
                        origin_x as i32 + (c * module) as i32,
                        origin_y as i32 + (r * module) as i32,
                        module as i32,
                        module as i32,
                        black,
                    );
                }
            }
        }
    }
    let red = [220, 38, 38, 255];
    canvas.fill_round_rect(x0 as i32 + 28, y0 as i32 + 232, 200, 12, 5, red);
}

/// Soft-edged fog curtain: horizontal fade at both ends multiplied by a vertical density ramp.
fn draw_fog_wall(canvas: &mut Canvas, x0: u32, y0: u32) {
    let lerp_stops = |t: f32, stops: &[(f32, f32)]| -> f32 {
        if t <= stops[0].0 {
            return stops[0].1;
        }
        for pair in stops.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            if t <= b.0 {
                let f = (t - a.0) / (b.0 - a.0).max(1e-6);
                return a.1 + (b.1 - a.1) * f;
            }
        }
        stops[stops.len() - 1].1
    };
    let h_stops = [(0.0_f32, 0.0_f32), (0.10, 0.90), (0.90, 0.90), (1.0, 0.0)];
    let v_stops = [(0.0_f32, 0.0_f32), (0.28, 0.85), (0.85, 0.95), (1.0, 0.55)];
    for y in 0..128u32 {
        let v = (y as f32 + 0.5) / 128.0;
        let vf = lerp_stops(v, &v_stops);
        for x in 0..256u32 {
            let u = (x as f32 + 0.5) / 256.0;
            let alpha = (lerp_stops(u, &h_stops) * vf * 255.0).round().clamp(0.0, 255.0) as u8;
            canvas.write_rgba(x0 + x, y0 + y, [244, 248, 252, alpha]);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn atlas_has_white_qr_and_sign_entries() {
        let atlas = Atlas::build(None);
        assert_eq!(atlas.pixels.len(), (ATLAS_W * ATLAS_H * 4) as usize);
        let white = atlas.white_uv();
        let idx = ((white[1] * ATLAS_H as f32) as u32 * ATLAS_W + (white[0] * ATLAS_W as f32) as u32) * 4;
        assert_eq!(&atlas.pixels[idx as usize..idx as usize + 3], &[255, 255, 255]);
        let qr = atlas.uv("qr");
        assert!(qr.u1 > qr.u0 && qr.v1 > qr.v0);
        let missing = atlas.uv("does-not-exist");
        assert!((missing.u1 - missing.u0).abs() < 1e-6);
        let pixel = |x: u32, y: u32| -> [u8; 4] {
            let i = ((y * ATLAS_W + x) * 4) as usize;
            [atlas.pixels[i], atlas.pixels[i + 1], atlas.pixels[i + 2], atlas.pixels[i + 3]]
        };
        // fog_wall lives at (384, 128), 256x128: transparent edges, denser centre.
        assert!(pixel(384, 200)[3] < 12);
        assert!(pixel(384 + 128, 128 + 70)[3] > 150);
        assert_eq!(pixel(384 + 128, 128 + 70)[..3], [244, 248, 252]);

        let h0 = atlas.uv("hint:0");
        let h1 = atlas.uv("hint:1");
        let h2 = atlas.uv("hint:2");
        let h3 = atlas.uv("hint:3");
        assert!(h0.u1 < h1.u0 && h1.u1 < h2.u0 && h2.u1 < h3.u0);
    }
}
