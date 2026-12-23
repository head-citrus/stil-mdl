//! Automatic STL -> one rigid Garry's Mod prop, with a matching compound PHY.
mod clearance;
mod gear;
pub mod mesh;
pub mod output;
pub mod physics;
mod polygon;
mod profile;
pub mod readback;
mod solid;
pub mod source;
pub mod stl;

use anyhow::{Result, ensure};
use mesh::Input;
use output::{Bundle, model_id};
use physics::{Method, volume};
use serde::Serialize;
use std::path::Path;

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub enum Size {
    #[default]
    Auto,
    /// Target length of the longest edge of the final bounding box.
    Longest(f64),
    /// Fixed HU per STL coordinate unit, for multi-file assemblies.
    Factor(f64),
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Material {
    #[default]
    Auto,
    Metal,
    Plastic,
    Wood,
    Rubber,
}
impl Material {
    pub fn label(self) -> &'static str {
        match self {
            Self::Auto => "Авто",
            Self::Metal => "Металл",
            Self::Plastic => "Пластик",
            Self::Wood => "Дерево",
            Self::Rubber => "Резина",
        }
    }
    fn props(self, is_mechanical: bool) -> (&'static str, [u8; 3], f64) {
        match self {
            Self::Auto => if is_mechanical {
                Self::Metal
            } else {
                Self::Plastic
            }
            .props(is_mechanical),
            Self::Metal => ("metal", [155, 172, 184], 1.0),
            Self::Wood => ("wood", [187, 138, 88], 0.65),
            Self::Plastic => ("plastic", [210, 217, 222], 0.52),
            Self::Rubber => ("rubber", [73, 78, 87], 0.8),
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Settings {
    pub size: Size,
    pub mass_kg: Option<f32>,
    pub material: Material,
}

#[derive(Clone, Debug, Serialize)]
pub struct Report {
    pub model: String,
    pub method: Method,
    pub dimensions_hu: [f64; 3],
    pub hu_per_stl_unit: f64,
    pub surface: &'static str,
    pub mass_kg: f32,
    pub rgb: [u8; 3],
    pub input_triangles: usize,
    pub render_triangles: usize,
    pub vertices: usize,
    pub removed: usize,
    pub reoriented: usize,
    pub hulls: usize,
    pub sections: usize,
    pub chord_tolerance_hu: f64,
    pub volume_difference_percent: Option<f64>,
    pub teeth: Option<usize>,
    pub bore_radius_hu: Option<f64>,
    pub pitch_radius_estimate_hu: Option<f64>,
    pub verified_probes: usize,
    pub internal_shells: usize,
    pub narrow_gap_estimate_hu: Option<f64>,
    pub warnings: Vec<String>,
}

#[derive(Clone, Copy)]
pub enum Stage {
    Read,
    Analyze,
    Build,
    Compile,
    Save,
}
impl Stage {
    pub fn label(self) -> &'static str {
        match self {
            Self::Read => "Чтение STL",
            Self::Analyze => "Поиск сечений и зазоров",
            Self::Build => "Проверка выпуклых частей",
            Self::Compile => "Сборка и проверка MDL и PHY",
            Self::Save => "Сохранение аддона",
        }
    }
    pub fn fraction(self) -> f32 {
        match self {
            Self::Read => 0.08,
            Self::Analyze => 0.28,
            Self::Build => 0.60,
            Self::Compile => 0.76,
            Self::Save => 0.95,
        }
    }
}

pub fn convert(path: &Path, settings: Settings, progress: impl Fn(Stage)) -> Result<Bundle> {
    progress(Stage::Read);
    let (input, crc) = stl::load(path)?;
    let name = path.file_stem().and_then(|s| s.to_str()).unwrap_or("prop");
    build(input, crc, name, settings, progress)
}

pub fn demo() -> Result<Bundle> {
    let bytes = include_bytes!("../examples/gear_16.stl");
    build(
        stl::parse(bytes)?,
        crc32fast::hash(bytes),
        "gear_16",
        Settings::default(),
        |_| {},
    )
}

fn build(
    mut input: Input,
    hash: u32,
    name: &str,
    settings: Settings,
    progress: impl Fn(Stage),
) -> Result<Bundle> {
    progress(Stage::Analyze);
    let mut col = physics::build(&mut input)?;
    let closed = input.topology.boundary == 0 && input.topology.non_manifold == 0;
    let gaps = if closed && col.method != Method::Solid {
        clearance::Clearances::from_mesh(&input.mesh)?
    } else {
        clearance::Clearances::default()
    };
    let gap = gaps.typical_narrow_width();
    let size = input.mesh.size();
    let longest = size.max_element();
    let factor = match settings.size {
        Size::Auto => {
            if let Some(g) = &col.gear {
                // Standard spur gears have da = m * (z + 2). A shared game
                // module keeps the pitch of mating gears equal across files.
                (3. * (g.teeth + 2) as f64).min(192.) / (2. * g.outer)
            } else {
                // Aim for a hand-sized prop, but avoid sub-unit thickness.
                (48. / longest)
                    .max(1.6 / size.min_element())
                    .max(gap.map_or(0., |w| 1.6 / w))
                    .min(144. / longest)
            }
        }
        Size::Longest(hu) => hu / longest,
        Size::Factor(n) => n * input.source_span / 100.,
    };
    let span = longest * factor;
    ensure!(
        (0.99..=1024.01).contains(&span),
        "Размер вне диапазона 1–1024 HU. Выберите автоматический масштаб."
    );
    let mut warnings = Vec::new();
    if size.min_element() * factor < 0.7 {
        warnings.push("Тонкая деталь. Для устойчивых контактов увеличьте размер.".into());
    }
    if let Some(g) = &col.gear
        && g.min_width * factor < 1.3
    {
        warnings.push("Узкие зазоры. Увеличьте размер или снизьте скорость вращения.".into());
    }
    if input.topology.boundary > 0 || input.topology.non_manifold > 0 {
        warnings.push(format!(
            "Открытых рёбер — {}, некорректных — {}. Проверьте коллизию.",
            input.topology.boundary, input.topology.non_manifold
        ));
    }
    if col.method == Method::Vhacd || col.method == Method::SampledProfile {
        warnings.push(
            "Приближённая коллизия. Проверьте мелкие вырезы и зазоры в режиме «Физика».".into(),
        );
    }
    if col.hulls.len() > 80 {
        warnings
            .push("Много выпуклых частей. Большое число копий увеличит нагрузку на физику.".into());
    }
    progress(Stage::Build);
    if gap.is_some_and(|w| w * factor < 0.7) {
        warnings.push(
            "Очень узкие полости. Для контактов с движущимися предметами увеличьте масштаб.".into(),
        );
    }
    let samples = gaps.samples(col.tolerance);
    let misses = gaps.misses(&col.hulls, col.tolerance);
    if misses == 0 {
        col.probes.extend(samples);
    } else {
        ensure!(
            misses * 100 < samples.len() * 6 && input.topology.cavities == 0,
            "Коллизия перекрывает зазоры ({} из {} проверок). Упростите скругления в исходной модели.",
            misses,
            samples.len()
        );
        warnings.push(format!(
            "Возможны перекрытия в узких местах ({} из {} проб). Проверьте коллизию.",
            misses,
            samples.len()
        ));
    }
    for p in &mut input.mesh.points {
        *p *= factor;
    }
    for h in &mut col.hulls {
        for p in &mut h.vertices {
            *p = p.map(|x| (x as f64 * factor) as f32);
        }
        physics::verify_hull(h)?;
    }
    for q in &mut col.probes {
        q.point *= factor;
    }
    let v: f64 = col.hulls.iter().map(volume).sum();
    let difference = if input.topology.boundary == 0
        && input.topology.non_manifold == 0
        && input.mesh.volume() > 0.
    {
        Some(100. * (v / input.mesh.volume() - 1.).abs())
    } else {
        None
    };
    if difference.is_some_and(|d| d > 5.) {
        warnings
            .push("Объём коллизии отличается от исходного больше чем на 5%. Сверьте форму.".into());
    }
    let (surface, rgb, density) = settings
        .material
        .props(col.gear.is_some() || col.layers > 0 || col.method == Method::Planes);
    // A gameplay prior, not an engineering weight estimate. STL carries
    // neither density nor units. Cap auto-mass for usable Sandbox props.
    let auto = (6. * density * (v / 1000.).powf(0.7)).clamp(1., 250.);
    let mass = settings
        .mass_kg
        .unwrap_or((auto * 10.).round() as f32 / 10.);
    ensure!(
        (1.0..=5000.0).contains(&mass),
        "Укажите массу от 1 до 5000 кг."
    );
    let id = model_id(name, hash, surface, factor, mass);
    progress(Stage::Compile);
    let files = source::compile(&id, &input.mesh, &col, surface, mass)?;
    let render_triangles = files.scene.triangles.len();
    let report = Report {
        model: format!("models/stl_mdl/{id}.mdl"),
        method: col.method,
        dimensions_hu: (size * factor).to_array(),
        hu_per_stl_unit: factor * 100. / input.source_span,
        surface,
        mass_kg: mass,
        rgb,
        input_triangles: input.source_tris,
        render_triangles,
        vertices: files.scene.positions.len(),
        removed: input.topology.discarded,
        reoriented: input.topology.repaired,
        hulls: col.hulls.len(),
        sections: col.layers,
        chord_tolerance_hu: col.tolerance * factor,
        volume_difference_percent: difference,
        teeth: col.gear.as_ref().map(|g| g.teeth),
        bore_radius_hu: col
            .gear
            .as_ref()
            .and_then(|g| g.bore_radius)
            .map(|r| r * factor),
        pitch_radius_estimate_hu: col
            .gear
            .as_ref()
            .map(|g| g.outer * factor * g.teeth as f64 / (g.teeth + 2) as f64),
        verified_probes: col.probes.len(),
        internal_shells: input.topology.cavities,
        narrow_gap_estimate_hu: gap.map(|w| w * factor),
        warnings,
    };
    Ok(Bundle::new(id, files, report))
}
