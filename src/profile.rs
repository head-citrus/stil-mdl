//! Detect straight and stepped extrusions along any dominant face normal.
//! In this case the union of extruded convex regions *is* the input solid.
//! No voxel grid, fitted cylinder, or connection-based convex wrapping.
use crate::{
    gear::{self, Gear, Probe},
    mesh::Mesh,
    polygon::{self, Loop},
};
use anyhow::{Context, Result, bail, ensure};
use glam::{DMat3, DVec2 as P, DVec3 as V};
use mdlc::phy::PhyHull;
use std::collections::{BTreeMap, HashMap};

pub(crate) mod rooms;
mod sweep;

struct Layer {
    lo: f64,
    hi: f64,
    loops: Vec<Loop>,
    gear: Option<Gear>,
}

pub struct Profile {
    basis: DMat3,
    layers: Vec<Layer>,
    pub straight: bool,
}

pub struct Cut {
    pub hulls: Vec<PhyHull>,
    pub gear: Option<Gear>,
    pub probes: Vec<Probe>,
    pub tol: f64,
    pub layers: usize,
    pub straight: bool,
}

fn normal_candidates(mesh: &Mesh) -> Vec<V> {
    let mut groups = BTreeMap::new();
    for &f in &mesh.faces {
        let [a, b, c] = mesh.tri(f);
        let mut n = (b - a).cross(c - a);
        if n[n.abs().max_position()] < 0. {
            n = -n;
        }
        let key = (n.normalize_or_zero() * 1000.)
            .round()
            .as_ivec3()
            .to_array();
        let sum = groups.entry(key).or_insert(V::ZERO);
        *sum += n;
    }
    let mut groups: Vec<_> = groups.into_values().collect();
    groups.sort_by(|a, b| b.length_squared().total_cmp(&a.length_squared()));
    let mut axes = vec![V::Z, V::X, V::Y];
    for n in groups.iter().take(6) {
        let dir = n.normalize_or_zero();
        if axes.iter().all(|a| dir.dot(*a).abs() < 1. - 1e-12) {
            axes.push(dir);
        }
    }
    axes
}

fn frame(z: V) -> DMat3 {
    let seed = if z.dot(V::Y).abs() < 0.9 { V::Y } else { V::Z };
    let x = seed.cross(z).normalize();
    DMat3::from_cols(x, z.cross(x), z)
}

fn levels(points: &[V], mesh: &Mesh) -> Option<(Vec<f64>, bool)> {
    let min = points.iter().map(|p| p.z).reduce(f64::min)?;
    let max = points.iter().map(|p| p.z).reduce(f64::max)?;
    let mut zs = vec![min, max];
    let (mut cap, mut oblique, mut total) = (0., 0., 0.);
    for &f in &mesh.faces {
        let [a, b, c] = f.map(|i| points[i as usize]);
        let n = (b - a).cross(c - a);
        let area = n.length();
        total += area;
        if (a.z - b.z).abs().max((a.z - c.z).abs()) < 0.00006 {
            cap += area;
            zs.push((a.z + b.z + c.z) / 3.);
        } else if n.z.abs() > area * 0.00004 {
            oblique += area;
        }
    }
    if cap < 1e-7 * total {
        return None;
    }
    zs.sort_by(f64::total_cmp);
    zs.dedup_by(|a, b| (*a - *b).abs() < 0.00012);
    if !(2..=22).contains(&zs.len()) {
        return None;
    }
    let straight = oblique < total * 0.000005;
    Some((zs, straight))
}

fn slice(points: &[V], mesh: &Mesh, z: f64) -> Option<Vec<Loop>> {
    // Use a topological edge key instead of rounded intersection positions.
    // The sample plane is picked between vertices, never on a cap.
    let mut ids = HashMap::new();
    let mut verts = Vec::new();
    let mut adj = Vec::<Vec<usize>>::new();
    for &f in &mesh.faces {
        let mut line = [0; 2];
        let mut cnt = 0;
        for (u, v) in polygon::edges(&f) {
            let (a, b) = (points[u as usize], points[v as usize]);
            if (a.z > z) == (b.z > z) {
                continue;
            }
            let key = (u.min(v), u.max(v));
            let id = *ids.entry(key).or_insert_with(|| {
                let p = a + (b - a) * ((z - a.z) / (b.z - a.z));
                verts.push(p.truncate());
                adj.push(Vec::with_capacity(2));
                verts.len() - 1
            });
            line[cnt] = id;
            cnt += 1;
        }
        if cnt == 2 {
            adj[line[0]].push(line[1]);
            adj[line[1]].push(line[0]);
        }
    }
    if adj.iter().any(|e| e.len() != 2) {
        return None;
    }
    let mut seen = vec![false; verts.len()];
    let mut loops = Vec::new();
    for start in 0..verts.len() {
        if seen[start] {
            continue;
        }
        let mut p = start;
        let mut prev = usize::MAX;
        let mut ring = Vec::new();
        while !seen[p] {
            seen[p] = true;
            ring.push(verts[p]);
            let n = if adj[p][0] == prev {
                adj[p][1]
            } else {
                adj[p][0]
            };
            prev = p;
            p = n;
        }
        if p != start || ring.len() < 3 {
            return None;
        }
        let ring = polygon::simplify(&ring, 0.000025);
        if polygon::area(&ring).abs() > 1e-8 {
            loops.push(ring);
        }
    }
    loops.sort_by(|a, b| polygon::area(b).abs().total_cmp(&polygon::area(a).abs()));
    Some(loops)
}

fn prism(p: &[P], lo: f64, hi: f64, transform: &impl Fn(V) -> V) -> PhyHull {
    // All incoming polygons are CCW. Build a watertight, outward-wound
    // polyhedron; the cap and wall must reference the very same vertices.
    let n = p.len() as u32;
    let vertices = [lo, hi]
        .into_iter()
        .flat_map(|z| {
            p.iter()
                .map(move |pt| transform(pt.extend(z)).as_vec3().to_array())
        })
        .collect();
    let mut faces = Vec::with_capacity(4 * p.len() - 4);
    for i in 1..n - 1 {
        faces.push([0, i + 1, i]);
        faces.push([n, n + i, n + i + 1]);
    }
    for i in 0..n {
        let j = (i + 1) % n;
        faces.push([i, j, j + n]);
        faces.push([i, j + n, i + n]);
    }
    PhyHull { vertices, faces }
}

impl Profile {
    pub fn detect(mesh: &Mesh) -> Option<Self> {
        let mut best = None;
        let mut best_score = f64::NEG_INFINITY;
        for z in normal_candidates(mesh) {
            let basis = frame(z);
            let projected: Vec<_> = mesh.points.iter().map(|&v| basis.transpose() * v).collect();
            let Some((zs, straight)) = levels(&projected, mesh) else {
                continue;
            };
            let mut layers = Vec::new();
            let mut valid = true;
            for pair in zs.windows(2) {
                let (lo, hi) = (pair[0], pair[1]);
                let mut mid = 0.5 * (lo + hi);
                if projected.iter().any(|p| (p.z - mid).abs() < 1e-7) {
                    mid = lo + (hi - lo) * 0.48135211;
                }
                let Some(loops) = slice(&projected, mesh, mid) else {
                    valid = false;
                    break;
                };
                if loops.is_empty() {
                    continue;
                }
                let gear = gear::detect(&loops, mid);
                layers.push(Layer {
                    lo,
                    hi,
                    loops,
                    gear,
                });
            }
            if !valid || layers.is_empty() {
                continue;
            }
            let toothed = layers.iter().any(|l| l.gear.is_some());
            if !straight && !toothed {
                continue;
            }
            let score = if toothed { 1000. } else { 0. } + if straight { 100. } else { 0. }
                - layers.len() as f64;
            if score > best_score {
                best_score = score;
                best = Some(Self {
                    basis,
                    layers,
                    straight,
                });
            }
            if straight && toothed {
                break;
            }
        }
        best
    }

    pub fn is_gear(&self) -> bool {
        self.layers.iter().any(|l| l.gear.is_some())
    }

    pub(crate) fn align_gear(&self, mesh: &mut Mesh) {
        if let Some(g) = self.reference_gear() {
            for p in &mut mesh.points {
                *p = self.basis.transpose() * *p - g.center.extend(0.);
            }
        }
    }

    pub(crate) fn reference_gear(&self) -> Option<&Gear> {
        self.layers
            .iter()
            .filter(|l| l.gear.is_some())
            .max_by(|a, b| (a.hi - a.lo).total_cmp(&(b.hi - b.lo)))?
            .gear
            .as_ref()
    }

    fn attempt(&self, tol: f64, limit: usize, transform: &impl Fn(V) -> V) -> Result<Vec<PhyHull>> {
        let mut hulls = Vec::new();
        for l in &self.layers {
            let polygons = polygon::partition(&l.loops, tol)?;
            ensure!(
                polygons.len() + hulls.len() <= limit,
                "Слишком много выпуклых частей."
            );
            if let Some(ref gear) = l.gear {
                ensure!(
                    gear.probes.iter().all(|q| polygons
                        .iter()
                        .any(|poly| polygon::inside(poly, q.point.truncate()))
                        == q.solid),
                    "При разбиении потерян зуб или перекрыто отверстие."
                );
            }
            for p in polygons {
                hulls.push(prism(&p, l.lo, l.hi, transform));
            }
        }
        ensure!(!hulls.is_empty(), "Пустое сечение.");
        Ok(hulls)
    }

    pub fn build(&self, mesh: &mut Mesh, limit: usize) -> Result<Cut> {
        let gear = self.reference_gear().cloned();
        let shift = gear.as_ref().map_or(V::ZERO, |g| g.center.extend(0.));
        let to_model = |v: V| {
            if gear.is_some() {
                v - shift
            } else {
                self.basis * v
            }
        };
        if !self.straight {
            let mut projected = mesh.clone();
            for p in &mut projected.points {
                *p = to_model(self.basis.transpose() * *p);
            }
            let cut = sweep::build(&projected, &self.layers, shift, limit)?;
            *mesh = projected;
            return Ok(cut);
        }
        let volume = mesh.volume();
        let mut best = None;

        let mut last_error = None;
        let max_tol = gear.as_ref().map_or(0.6, |g| (g.depth * 0.06).min(0.48));
        // A fine circle can require hundreds of pieces to describe the
        // inside of a bore. Trade a tiny measured chord error for far
        // fewer contacts, without removing a single through-hole.
        for tol in [
            0.00003, 0.008, 0.018, 0.035, 0.065, 0.105, 0.16, 0.235, 0.32, 0.46, 0.6,
        ] {
            if tol > max_tol {
                break;
            }
            let hulls = match self.attempt(tol, limit, &to_model) {
                Ok(h) => h,
                Err(err) => {
                    last_error = Some(err);
                    continue;
                }
            };
            let got: f64 = hulls.iter().map(super::physics::volume).sum();
            let delta = (got / volume - 1.).abs();
            if !delta.is_finite() || delta > 0.018 {
                continue;
            }
            // Start at STL precision. Only relax the chord tolerance
            // when the finer partition does not fit in the PHY budget.
            if crate::physics::fits_debug_mesh(&hulls)
                && hulls.iter().all(|h| crate::physics::verify_hull(h).is_ok())
            {
                best = Some((tol, hulls));
                break;
            }
        }
        let Some((tol, hulls)) = best else {
            if let Some(err) = last_error {
                return Err(err).context("Не удалось сохранить профиль в бюджете физики.");
            }
            bail!("Объём сечений не совпадает с исходной моделью.");
        };
        let mut probes = Vec::new();
        for l in &self.layers {
            if let Some(g) = &l.gear {
                probes.extend(g.probes.iter().map(|q| Probe {
                    point: to_model(q.point),
                    solid: q.solid,
                }));
            }
        }
        self.align_gear(mesh);
        Ok(Cut {
            hulls,
            gear,
            probes,
            tol,
            layers: self.layers.len(),
            straight: self.straight,
        })
    }
}
