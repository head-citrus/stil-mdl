use crate::{
    gear::{Gear, Probe},
    mesh::{Face, Input, Mesh, signed_volume},
    profile::{Cut, Profile},
};
use anyhow::{Context, Result, bail, ensure};
use glam::{DVec3 as V, Vec3};
use mdlc::phy::PhyHull;
use parry3d::transformation::vhacd::{VHACD, VHACDParameters};
use serde::Serialize;

type Hull = PhyHull;
/// Application performance budget, not an engine format limit.
pub const MAX_HULLS: usize = 768;
const STANDARD_BUDGET: usize = 384;

#[derive(Clone, Copy, PartialEq, Debug, Serialize)]
pub enum Method {
    Solid,
    Planes,
    Tangents,
    Profile,
    Layers,
    Swept,
    Vhacd,
}
impl Method {
    pub fn label(self) -> &'static str {
        match self {
            Self::Tangents => "Плоскости полости",
            Self::Planes => "Грани и полости",
            Self::Solid => "Выпуклая форма",
            Self::Profile => "Контур детали",
            Self::Layers => "Ступенчатый профиль",
            Self::Swept => "По траектории зубьев",
            Self::Vhacd => "Объёмное разбиение",
        }
    }
}

pub struct Collision {
    pub hulls: Vec<Hull>,
    pub method: Method,
    pub layers: usize,
    pub tolerance: f64,
    pub gear: Option<Gear>,
    pub probes: Vec<Probe>,
}

pub fn vertex(h: &Hull, i: u32) -> V {
    Vec3::from_array(h.vertices[i as usize]).as_dvec3()
}

pub fn volume(h: &Hull) -> f64 {
    h.faces
        .iter()
        .map(|f| signed_volume(f.map(|i| vertex(h, i))))
        .sum::<f64>()
        .abs()
}

pub fn contains(h: &Hull, q: V, tol: f64) -> bool {
    h.faces.iter().all(|f| {
        let [a, b, c] = f.map(|i| vertex(h, i));
        let n = (b - a).cross(c - a);
        n.dot(q - a) <= tol * n.length()
    })
}

/// Broad phase for the thousands of independent STL and binary probes.
pub(crate) struct Query<'a>(Vec<(V, V, &'a Hull)>);
impl<'a> Query<'a> {
    pub fn new(hulls: &'a [Hull]) -> Self {
        Self(
            hulls
                .iter()
                .map(|h| {
                    let (lo, hi) = crate::mesh::bounds(
                        h.vertices.iter().map(|&v| Vec3::from_array(v).as_dvec3()),
                    );
                    (lo, hi, h)
                })
                .collect(),
        )
    }

    pub fn hit(&self, p: V, tol: f64) -> bool {
        let pad = V::splat(tol);
        self.0.iter().any(|&(lo, hi, h)| {
            p.cmpge(lo - pad).all() && p.cmple(hi + pad).all() && contains(h, p, tol)
        })
    }
}

pub fn verify_hull(h: &Hull) -> Result<()> {
    ensure!(
        h.vertices.len() >= 4 && h.faces.len() >= 4 && volume(h) > 1e-10,
        "Вырожденная часть коллизии."
    );
    let center = h
        .vertices
        .iter()
        .map(|v| Vec3::from_array(*v).as_dvec3())
        .sum::<V>()
        / h.vertices.len() as f64;
    let r = h
        .vertices
        .iter()
        .map(|p| Vec3::from_array(*p).as_dvec3().distance(center))
        .fold(0., f64::max);
    for f in &h.faces {
        let [a, b, c] = f.map(|i| vertex(h, i));
        let n = (b - a).cross(c - a);
        ensure!(
            n.is_finite() && n.length() > 1e-10,
            "В коллизии обнаружена грань нулевой площади."
        );
        let normal = n.normalize();
        ensure!(
            normal.dot(center - a) < 0.000001
                && h.vertices
                    .iter()
                    .all(|p| normal.dot(Vec3::from_array(*p).as_dvec3() - a)
                        <= r * 0.00008 + 0.00005),
            "Невыпуклая или перевёрнутая часть физической модели."
        );
    }
    Ok(())
}

fn reduced_hull(points: &[Vec3], max: usize) -> Result<Hull> {
    ensure!(points.len() >= 4, "У части модели нет объёма.");
    let mut support = Vec::new();
    if points.len() > max {
        // Preserve the six AABB extrema, then sample the support function
        // over a Fibonacci sphere. All selected points are on the input.
        for d in [
            Vec3::X,
            Vec3::Y,
            Vec3::Z,
            Vec3::NEG_X,
            Vec3::NEG_Y,
            Vec3::NEG_Z,
        ]
        .into_iter()
        .chain((0..max - 6).map(|i| {
            let z = (i as f32 + 0.5) * 2. / (max - 6) as f32 - 1.;
            let r = (1. - z * z).sqrt();
            let (s, c) = (i as f32 * 2.3999631).sin_cos();
            Vec3::new(r * c, r * s, z)
        })) {
            let v = *points
                .iter()
                .max_by(|a, b| a.dot(d).total_cmp(&b.dot(d)))
                .unwrap();
            if !support.contains(&v) {
                support.push(v);
            }
        }
    } else {
        support.extend_from_slice(points);
    }
    let h = Hull::from_points(&support.iter().map(|v| v.to_array()).collect::<Vec<_>>())?;
    verify_hull(&h)?;
    Ok(h)
}

pub fn reduce_mesh(mesh: &Mesh, target: usize, error: f32) -> Mesh {
    if mesh.faces.len() <= target {
        return mesh.clone();
    }
    let p: Vec<[f32; 3]> = mesh.points.iter().map(|v| v.as_vec3().to_array()).collect();
    let idx = meshopt::simplify_decoder(
        mesh.faces.as_flattened(),
        &p,
        target * 3,
        error,
        meshopt::SimplifyOptions::None,
        None,
    );
    if idx.is_empty() {
        return mesh.clone();
    }
    let faces: Vec<Face> = idx.chunks_exact(3).map(|f| [f[0], f[1], f[2]]).collect();
    mesh.piece(&faces)
}

pub(crate) fn convex(mesh: &Mesh) -> bool {
    // A closed oriented polyhedron is convex iff all local dihedral
    // angles are convex. This avoids mistaking a small bore for noise.
    let mut opposite = std::collections::HashMap::new();
    for &f in &mesh.faces {
        for j in 0..3 {
            let (a, b, c) = (f[j], f[(j + 1) % 3], f[(j + 2) % 3]);
            if let Some(k) = opposite.remove(&(b, a)) {
                let delta: V = mesh.points[k as usize] - mesh.points[a as usize];
                if mesh.normal(f).dot(delta) > 0.00003 {
                    return false;
                }
            } else {
                opposite.insert((a, b), c);
            }
        }
    }
    opposite.is_empty()
}

/// Use the voxel grid only to find splitting planes. Intersect the input
/// triangles with the resulting cells instead of exporting voxel corners.
fn decompose(mesh: &Mesh, limit: usize, closed: bool) -> Result<(Vec<Hull>, bool)> {
    let v = mesh.volume();
    if closed && convex(mesh) && mesh.points.len() <= 1900 {
        // Keep all original facets, including shallow bevels. Re-hulling
        // sampled directions loses small edges even on a convex object.
        let hull = Hull {
            vertices: mesh.points.iter().map(|p| p.as_vec3().to_array()).collect(),
            faces: mesh.faces.clone(),
        };
        if verify_hull(&hull).is_ok() {
            return Ok((vec![hull], false));
        }
    }
    let work = reduce_mesh(mesh, 36000, 0.0008);
    let points: Vec<_> = work.points.iter().map(|v| v.as_vec3()).collect();
    if closed && convex(mesh) {
        return Ok((vec![reduced_hull(&points, 1024)?], true));
    }
    let clearances = if closed {
        crate::clearance::Clearances::from_mesh(mesh)?
    } else {
        Default::default()
    };
    let mut best = None;
    let mut score = f64::INFINITY;
    for (resolution, concavity, parts) in [(64, 0.001, 48), (88, 0.00035, 96), (112, 0.00012, 192)]
    {
        let params = VHACDParameters {
            resolution,
            concavity,
            max_convex_hulls: parts.min(limit as u32),
            ..Default::default()
        };
        let result = std::panic::catch_unwind(|| {
            let parts = VHACD::decompose(&params, &points, &work.faces, true);
            parts.compute_exact_convex_hulls(&points, &work.faces)
        });
        let Ok(raw) = result else { continue };
        if raw.len() > limit {
            continue;
        }
        let mut hulls = Vec::new();
        for (vs, _) in raw {
            if vs.len() < 4 {
                continue;
            }
            if let Ok(h) = reduced_hull(&vs, 104).or_else(|_| reduced_hull(&vs, 48)) {
                if volume(&h) > 1e-7 {
                    hulls.push(h);
                }
            }
        }
        if hulls.is_empty() {
            continue;
        }
        let total: f64 = hulls.iter().map(volume).sum();
        let delta = if closed { (total / v - 1.).abs() } else { 0. };
        if hulls.len() == 1 && (delta > 0.005 || !closed) {
            continue;
        }
        if delta > 0.12 || clearances.misses(&hulls, 0.) != 0 {
            continue;
        }
        let cost = delta + 0.00005 * hulls.len() as f64;
        if cost < score {
            score = cost;
            best = Some(hulls);
        }
        if delta < 0.005 && best.is_some() {
            break;
        }
    }
    Ok((best.context("Не удалось построить надёжную составную коллизию. Проверьте замкнутость сетки и тонкие стенки.")?,true))
}

pub fn build(input: &mut Input) -> Result<Collision> {
    if let Some(profile) = Profile::detect(&input.mesh) {
        match profile.build(
            &mut input.mesh,
            if profile.straight {
                STANDARD_BUDGET
            } else {
                MAX_HULLS
            },
        ) {
            Ok(Cut {
                hulls,
                gear,
                probes,
                tol,
                layers,
                straight,
            }) => {
                let method = if !straight {
                    Method::Swept
                } else if layers > 1 {
                    Method::Layers
                } else {
                    Method::Profile
                };
                return Ok(Collision {
                    hulls,
                    method,
                    gear,
                    probes,
                    layers,
                    tolerance: tol,
                });
            }
            Err(err) if profile.is_gear() => {
                return Err(err.context(
                    "Не удалось сохранить все зубья. Сборка остановлена до записи файлов.",
                ));
            }
            Err(_) => {}
        }
    }
    let closed = input.topology.boundary == 0 && input.topology.non_manifold == 0;
    if closed && !convex(&input.mesh) {
        if let Ok(hulls) = crate::solid::partition(&input.mesh, MAX_HULLS) {
            return Ok(Collision {
                hulls,
                method: Method::Planes,
                layers: 0,
                tolerance: 0.,
                gear: None,
                probes: Vec::new(),
            });
        }
        if input.topology.cavities == 1
            && input.topology.parts.len() == 2
            && let Ok(hulls) = crate::solid::subtract_convex(input, STANDARD_BUDGET)
        {
            return Ok(Collision {
                hulls,
                method: Method::Tangents,
                layers: 0,
                tolerance: 0.,
                gear: None,
                probes: Vec::new(),
            });
        }
        ensure!(
            input.topology.cavities == 0,
            "Не удалось точно разложить закрытую полость. Уменьшите детализацию стенок в CAD."
        );
    }
    let mut hulls = Vec::new();
    let mut approx = false;
    if closed && input.topology.parts.len() > 1 {
        ensure!(
            input.topology.parts.len() <= MAX_HULLS,
            "Слишком много отдельных тел. Экспортируйте их из CAD отдельно."
        );
        for r in &input.topology.parts {
            let piece = input.mesh.piece(&input.mesh.faces[r.clone()]);
            let (part, approximate) = decompose(&piece, MAX_HULLS - hulls.len(), true)?;
            hulls.extend(part);
            approx |= approximate;
            if hulls.len() > MAX_HULLS {
                bail!("Слишком много частей для динамической коллизии.");
            }
        }
    } else {
        (hulls, approx) = decompose(&input.mesh, MAX_HULLS, closed)?;
    }
    Ok(Collision {
        hulls,
        method: if approx { Method::Vhacd } else { Method::Solid },
        gear: None,
        probes: Vec::new(),
        layers: 0,
        tolerance: 0.,
    })
}
