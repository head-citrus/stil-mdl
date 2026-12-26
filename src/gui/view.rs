//! Orthographic, depth-tested software preview of the decoded Source files.
//! Only re-render on camera, viewport or model changes.
use super::{ACCENT, DIM, TEXT};
use eframe::egui::*;
use glam::{Mat3, Vec3 as V};
use stl_mdl::readback::Scene;

#[derive(PartialEq, Clone, Copy, Default)]
enum Mode {
    #[default]
    Model,
    Physics,
    Compare,
    Cut,
}

#[derive(Clone, Copy, PartialEq)]
struct Camera {
    yaw: f32,
    pitch: f32,
    zoom: f32,
    pan: Vec2,
    mode: Mode,
    axis: usize,
    level: f32,
    pixels_per_hu: f32,
    ratio: f32,
    rgb: [u8; 3],
}
impl Default for Camera {
    fn default() -> Self {
        Self {
            yaw: 0.45,
            pitch: 0.76,
            zoom: 1.,
            pan: Vec2::ZERO,
            mode: Mode::Model,
            axis: 2,
            level: 0.5,
            pixels_per_hu: 0.,
            ratio: 1.,
            rgb: [0; 3],
        }
    }
}

#[derive(Default)]
pub struct View {
    cam: Camera,
    cache: Option<(Camera, [usize; 2], TextureHandle)>,
}

impl View {
    pub fn reset(&mut self) {
        *self = Self::default();
    }
    pub fn toolbar(&mut self, ui: &mut Ui, compiled: bool) {
        if !compiled {
            self.cam.mode = Mode::Model;
        }
        ui.horizontal(|ui| {
            for (mode, label) in [
                (Mode::Model, "Модель"),
                (Mode::Physics, "Коллизия"),
                (Mode::Compare, "Наложение"),
                (Mode::Cut, "Разрез"),
            ] {
                if !compiled && mode != Mode::Model {
                    continue;
                }
                if ui.selectable_label(self.cam.mode == mode, label).clicked() {
                    self.cam.mode = mode;
                }
            }
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if ui.button("Вписать").clicked() {
                    self.cam = Camera {
                        mode: self.cam.mode,
                        ..Default::default()
                    };
                }
                if ui.button("+").clicked() {
                    self.cam.zoom = (self.cam.zoom * 1.25).min(16.);
                }
                if ui.button("−").clicked() {
                    self.cam.zoom = (self.cam.zoom / 1.25).max(0.015);
                }
            });
        });
        if self.cam.mode == Mode::Cut {
            ui.horizontal(|ui| {
                for (i, s) in ["X", "Y", "Z"].iter().enumerate() {
                    ui.selectable_value(&mut self.cam.axis, i, *s);
                }
                ui.add(Slider::new(&mut self.cam.level, 0.001..=0.999).show_value(false));
                ui.label(format!("{:.1} %", self.cam.level * 100.));
                ui.colored_label(ACCENT, "Оба");
                ui.colored_label(MISSING, "Только MDL");
                ui.colored_label(EXCESS, "Только PHY");
            });
        }
    }

    pub fn show(
        &mut self,
        ui: &mut Ui,
        scene: &Scene,
        rgb: [u8; 3],
        demo: bool,
        ratio: f32,
        cube: &Scene,
    ) {
        let (rect, response) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
        if rect.width() < 2. || rect.height() < 2. {
            return;
        }
        let delta = response.drag_delta();
        let cut = self.cam.mode == Mode::Cut;
        if cut || response.dragged_by(PointerButton::Secondary) {
            self.cam.pan += delta;
        } else {
            self.cam.yaw += delta.x * 0.009;
            self.cam.pitch = (self.cam.pitch + delta.y * 0.009).clamp(-1.571, 1.571);
        }
        if response.double_clicked() {
            self.cam = Camera {
                mode: self.cam.mode,
                ..Default::default()
            };
        }
        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            let old = self.cam.zoom;
            self.cam.zoom = (old * (scroll * 0.0025).exp()).clamp(0.015, 16.);
            if let Some(pos) = response.hover_pos() {
                self.cam.pan += (pos - rect.center() - self.cam.pan) * (1. - self.cam.zoom / old);
            }
        }
        // Fit once on selection or explicit reset. A slider move changes
        // only model coordinates, never the number of pixels per HU.
        if self.cam.pixels_per_hu == 0. {
            let frame_hu = extent(scene) * ratio;
            let reference = extent(cube) * 1.65;
            self.cam.pixels_per_hu = (rect.width() * 0.91 / (frame_hu * 1.35 + reference))
                .min(rect.height() * 0.77 / (frame_hu * 1.12).max(reference));
        }
        let resizing = self.cam.ratio != ratio;
        self.cam.ratio = ratio;
        self.cam.rgb = rgb;
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 10, Color32::from_rgb(15, 21, 30));
        for y in 0..(rect.height() / 26.) as i32 {
            for x in 0..(rect.width() / 26.) as i32 {
                painter.circle_filled(
                    rect.min + vec2(13. + x as f32 * 26., 13. + y as f32 * 26.),
                    1.,
                    Color32::from_rgb(42, 52, 66),
                );
            }
        }
        let factor = (if response.dragged() || resizing {
            0.85_f32
        } else {
            1.6_f32
        })
        .min(1850. / rect.width().max(rect.height()));
        let size = [
            (rect.width() * factor).max(1.) as usize,
            (rect.height() * factor).max(1.) as usize,
        ];
        if self
            .cache
            .as_ref()
            .is_none_or(|(c, s, _)| *c != self.cam || *s != size)
        {
            let buffer = draw(scene, self.cam, cube, size, factor);
            if resizing {
                ui.ctx().request_repaint();
            }
            self.cache = Some((
                self.cam,
                size,
                ui.ctx()
                    .load_texture("scene", buffer, TextureOptions::LINEAR),
            ));
        }
        let tex = &self.cache.as_ref().unwrap().2;
        painter.image(
            tex.id(),
            rect,
            Rect::from_min_max(Pos2::ZERO, pos2(1., 1.)),
            Color32::WHITE,
        );
        if !cut {
            let origin = rect.left_bottom() + vec2(52., -54.);
            for (dir, label, color) in [
                (V::X, "X", EXCESS),
                (V::Y, "Y", ACCENT),
                (V::Z, "Z", MISSING),
            ] {
                let v = rotation(self.cam) * dir;
                let end = vec2(v.x, -v.y);
                painter.line_segment([origin, origin + end * 27.], Stroke::new(1.7_f32, color));
                painter.text(
                    origin + end * 37.,
                    Align2::CENTER_CENTER,
                    label,
                    FontId::monospace(12.),
                    color,
                );
            }
        }
        let hint = if demo {
            "Демо  /  gear_16.stl"
        } else if cut {
            "Сечение MDL и PHY"
        } else if self.cam.mode == Mode::Compare {
            "Зелёный контур — границы частей PHY"
        } else {
            "ЛКМ  вращать     ПКМ  двигать     Колесо  масштаб"
        };
        painter.text(
            rect.left_top() + vec2(16., 14.),
            Align2::LEFT_TOP,
            hint,
            FontId::proportional(13.),
            DIM,
        );
        painter.text(
            rect.right_bottom() - vec2(15., 14.),
            Align2::RIGHT_BOTTOM,
            format!("{:.0} %", self.cam.zoom * 100.),
            FontId::monospace(13.),
            TEXT,
        );
    }
}

fn rotation(c: Camera) -> Mat3 {
    if c.mode == Mode::Cut {
        let axes = [V::X, V::Y, V::Z];
        Mat3::from_cols(axes[(c.axis + 1) % 3], axes[(c.axis + 2) % 3], axes[c.axis]).transpose()
    } else {
        Mat3::from_rotation_x(c.pitch - std::f32::consts::FRAC_PI_2) * Mat3::from_rotation_z(c.yaw)
    }
}
const MISSING: Color32 = Color32::from_rgb(94, 159, 255);
const EXCESS: Color32 = Color32::from_rgb(255, 144, 72);

struct Surface {
    size: [usize; 2],
    z: Vec<f32>,
    part: Vec<u16>,
    pixels: Vec<Color32>,
}

impl Surface {
    fn new(size: [usize; 2]) -> Self {
        let n = size[0] * size[1];
        Self {
            size,
            z: vec![f32::NEG_INFINITY; n],
            part: vec![0; n],
            pixels: vec![Color32::TRANSPARENT; n],
        }
    }
    fn triangle(&mut self, [a, b, c]: [V; 3], normals: [V; 3], color: V, id: u16) {
        let [w, h] = self.size;
        let lo = a.min(b).min(c);
        let hi = a.max(b).max(c);
        let ab = b - a;
        let ac = c - a;
        let den = ab.x * ac.y - ab.y * ac.x;
        if den.abs() < 1e-6 {
            return;
        }
        for y in (lo.y.ceil() as usize)..=(hi.y as usize).min(h - 1) {
            for x in (lo.x.ceil() as usize)..=(hi.x as usize).min(w - 1) {
                let dx = x as f32 - a.x;
                let dy = y as f32 - a.y;
                let u = (dx * ac.y - dy * ac.x) / den;
                let v = (ab.x * dy - ab.y * dx) / den;
                if u < -1e-5 || v < -1e-5 || u + v > 1.00001 {
                    continue;
                }
                let z = a.z + u * ab.z + v * ac.z;
                let i = y * w + x;
                if z <= self.z[i] {
                    continue;
                }
                self.z[i] = z;
                self.part[i] = id;
                let n = (normals[0] * (1. - u - v) + normals[1] * u + normals[2] * v)
                    .normalize_or_zero();
                let light = n.dot(V::new(-0.49, 0.69, 0.53)).max(0.);
                let spec = n.dot(V::new(-0.28, 0.39, 0.877)).max(0.).powi(24);
                let rim = (1. - n.z.abs()).powi(3);
                let falloff =
                    1.14 - 0.3 * (y as f32 / h as f32) - 0.22 * (x as f32 / w as f32 - 0.5);
                let shade = color * (0.34 + light * 0.80) * falloff
                    + V::splat(63. * spec)
                    + V::new(17., 35., 44.) * rim;
                self.pixels[i] = Color32::from_rgb(shade.x as u8, shade.y as u8, shade.z as u8);
            }
        }
    }

    // Scan-convert each closed mesh independently. Use parity for nested
    // visual loops, union for convex leaves (overlap never cancels out).
    fn section(&mut self, points: &[V], faces: &[[u32; 3]], bit: u16) {
        let [w, h] = self.size;
        let mut rows = vec![Vec::<f32>::new(); h];
        for f in faces {
            let tri = f.map(|i| points[i as usize]);
            let mut first = None;
            for k in 0..3 {
                let (a, b) = (tri[k], tri[(k + 1) % 3]);
                if (a.z > 0.) == (b.z > 0.) {
                    continue;
                }
                let p = a.lerp(b, a.z / (a.z - b.z));
                if let Some(q) = first.replace(p) {
                    let (l, r) = if p.y < q.y { (p, q) } else { (q, p) };
                    let start = (l.y.ceil() as usize).min(h);
                    let end = (r.y.ceil() as usize).min(h);
                    for (dy, row) in rows[start..end].iter_mut().enumerate() {
                        row.push(l.x + (r.x - l.x) * ((dy + start) as f32 - l.y) / (r.y - l.y));
                    }
                }
            }
        }
        for (y, row) in rows.iter_mut().enumerate() {
            row.sort_unstable_by(f32::total_cmp);
            for span in row.chunks_exact(2) {
                for x in (span[0].ceil() as usize)..(span[1].ceil() as usize).min(w) {
                    self.part[y * w + x] |= bit;
                }
            }
        }
    }
}

pub fn extent(scene: &Scene) -> f32 {
    let (a, b) = scene
        .positions
        .iter()
        .fold((V::INFINITY, V::NEG_INFINITY), |(a, b), &p| {
            (a.min(p), b.max(p))
        });
    (b - a).max_element()
}

fn draw(scene: &Scene, c: Camera, cube: &Scene, size: [usize; 2], factor: f32) -> ColorImage {
    let rgb = c.rgb;
    let [w, h] = size;
    let (lo, hi) = scene
        .positions
        .iter()
        .fold((V::INFINITY, V::NEG_INFINITY), |(a, b), &p| {
            (a.min(p), b.max(p))
        });
    let mut origin = (lo + hi) * 0.5;
    let rot = rotation(c);
    let cut = c.mode == Mode::Cut;
    if cut {
        origin[c.axis] = lo.lerp(hi, c.level)[c.axis];
    }
    let reference = if cut { 0. } else { extent(cube) * 1.65 };
    let per_hu = c.pixels_per_hu * factor;
    let reserve = per_hu * reference;
    let scale = c.zoom * per_hu * c.ratio;
    let project = |p: V| {
        (rot * (p - origin)) * V::new(scale, -scale, scale)
            + V::new(
                (w as f32 - reserve) / 2. + c.pan.x * factor,
                h as f32 / 2. + c.pan.y * factor,
                0.,
            )
    };
    let mut model = Surface::new(size);
    if c.mode != Mode::Physics {
        let points: Vec<_> = scene.positions.iter().copied().map(project).collect();
        if cut {
            model.section(&points, &scene.triangles, 1);
        } else {
            let normals: Vec<_> = scene.normals.iter().map(|&n| rot * n).collect();
            for f in &scene.triangles {
                model.triangle(
                    f.map(|i| points[i as usize]),
                    f.map(|i| normals[i as usize]),
                    V::from_array(rgb.map(f32::from)),
                    1,
                );
            }
        }
    }
    if c.mode != Mode::Model {
        let mut phy = Surface::new(size);
        for (id, hull) in scene.hulls.iter().enumerate() {
            let vertices: Vec<_> = hull
                .vertices
                .iter()
                .map(|&p| project(V::from_array(p)))
                .collect();
            if cut {
                model.section(&vertices, &hull.faces, 2);
                continue;
            }
            let palette = [
                V::new(53., 203., 175.),
                V::new(78., 152., 219.),
                V::new(130., 129., 233.),
                V::new(68., 183., 216.),
                V::new(152., 213., 164.),
            ];
            for f in &hull.faces {
                let [a, b, d] = f.map(|i| V::from_array(hull.vertices[i as usize]));
                let normal = rot * (b - a).cross(d - a).normalize_or_zero();
                phy.triangle(
                    f.map(|i| vertices[i as usize]),
                    [normal; 3],
                    palette[id % palette.len()],
                    id as u16 + 1,
                );
            }
        }
        for i in 0..w * h {
            if cut {
                model.pixels[i] = match model.part[i] {
                    1 => MISSING,
                    2 => EXCESS,
                    3 => ACCENT,
                    _ => Color32::TRANSPARENT,
                };
            } else if phy.part[i] != 0 {
                let edge = (i >= w && phy.part[i - w] != phy.part[i])
                    || (i % w != 0 && phy.part[i - 1] != phy.part[i]);
                if c.mode == Mode::Physics {
                    model.pixels[i] = if edge {
                        Color32::from_rgb(12, 46, 54)
                    } else {
                        phy.pixels[i]
                    };
                } else if edge || model.part[i] == 0 {
                    model.pixels[i] = ACCENT;
                } else {
                    model.pixels[i] = model.pixels[i].gamma_multiply(0.76);
                }
            }
        }
    }
    if !cut {
        // Separate strip and depth buffer keep the reference visible
        // when the user scales or pans the selected model past the edge.
        let width = (reserve + 0.05 * w as f32).ceil().clamp(1., w as f32) as usize;
        let mut tile = Surface::new([width, h]);
        let center = V::new(width as f32 * 0.5, h as f32 * 0.5, 0.);
        let rot = rotation(Camera::default());
        let points: Vec<_> = cube
            .positions
            .iter()
            .map(|&p| center + rot * p * V::new(1., -1., 1.) * per_hu * c.zoom)
            .collect();
        for f in &cube.triangles {
            tile.triangle(
                f.map(|i| points[i as usize]),
                f.map(|i| rot * cube.normals[i as usize]),
                V::new(69., 201., 173.),
                1,
            );
        }
        for (dst, src) in model
            .pixels
            .chunks_exact_mut(w)
            .zip(tile.pixels.chunks_exact(width))
        {
            dst[w - width..].copy_from_slice(src);
        }
    }
    ColorImage::new(size, model.pixels)
}
