//! Boundary-plane BSP for drilled, non-extruded mechanical parts.
//! In particular an angled bore is cut at its *own* face planes. Sampling
//! horizontal slices would instead turn its walls into a staircase.
use crate::{
    mesh::{Mesh, bounds},
    physics::{verify_hull, volume},
};
use anyhow::{Result, bail, ensure};
use glam::DVec3 as V;
use mdlc::phy::PhyHull;

type Polygon = Vec<V>;
const EPS: f64 = 0.000025;

#[derive(Clone, Copy)]
struct Plane {
    n: V,
    d: f64,
}
impl Plane {
    fn dist(self, p: V) -> f64 {
        self.n.dot(p) - self.d
    }
    fn side(self, poly: &[V]) -> u8 {
        let mut flags = 0;
        for &v in poly {
            let d = self.dist(v);
            if d > EPS {
                flags |= 1;
            }
            if d < -EPS {
                flags |= 2;
            }
            if flags == 3 {
                break;
            }
        }
        flags
    }

    fn split(self, poly: &[V]) -> [Polygon; 2] {
        let mut back = Vec::new();
        let mut front = Vec::new();
        let mut a = *poly.last().unwrap();
        let mut da = self.dist(a);
        for &b in poly {
            let db = self.dist(b);
            if (da > EPS && db < -EPS) || (da < -EPS && db > EPS) {
                let v = a + (b - a) * (da / (da - db));
                front.push(v);
                back.push(v);
            }
            if db <= EPS {
                back.push(b);
            }
            if db >= -EPS {
                front.push(b);
            }
            a = b;
            da = db;
        }
        [back, front]
    }
}

struct Face {
    p: Polygon,
    plane: Plane,
}
impl Face {
    fn area(&self) -> f64 {
        let p = &self.p;
        (2..p.len())
            .map(|i| (p[i - 1] - p[0]).cross(p[i] - p[0]).length())
            .sum()
    }
}

struct Cell(Vec<Polygon>);
impl Cell {
    fn block(mesh: &Mesh) -> Cell {
        let (lo, hi) = bounds(mesh.points.iter().copied());
        let points: Vec<_> = (0..8)
            .map(|i| {
                V::new(
                    if i & 1 != 0 { hi.x } else { lo.x },
                    if i & 2 != 0 { hi.y } else { lo.y },
                    if i & 4 != 0 { hi.z } else { lo.z },
                )
            })
            .collect();
        Self(
            [
                [0, 1, 3, 2],
                [4, 5, 7, 6],
                [0, 2, 6, 4],
                [1, 3, 7, 5],
                [0, 1, 5, 4],
                [2, 3, 7, 6],
            ]
            .iter()
            .map(|f| f.iter().map(|&i| points[i]).collect())
            .collect(),
        )
    }

    fn split(self, plane: Plane) -> [Option<Self>; 2] {
        let mut sides = [Vec::new(), Vec::new()];
        let mut cut = Vec::new();
        for poly in self.0 {
            match plane.side(&poly) {
                1 => sides[1].push(poly),
                2 => sides[0].push(poly),
                3 => {
                    let [a, b] = plane.split(&poly);
                    sides[0].push(a);
                    sides[1].push(b);
                }
                _ => cut = poly,
            }
        }
        if sides[0].is_empty() || sides[1].is_empty() {
            return sides.map(|mut faces| {
                if faces.is_empty() {
                    return None;
                }
                if cut.len() >= 3 {
                    faces.push(std::mem::take(&mut cut));
                }
                Some(Cell(faces))
            });
        }
        for &p in sides[0].iter().flatten() {
            if plane.dist(p).abs() <= EPS && !cut.iter().any(|q| q.distance_squared(p) < EPS * EPS)
            {
                cut.push(p);
            }
        }
        if cut.len() >= 3 {
            let c = cut.iter().copied().sum::<V>() / cut.len() as f64;
            let x = plane.n.any_orthonormal_vector();
            let y = plane.n.cross(x);
            let theta = |p: V| (p - c).dot(y).atan2((p - c).dot(x));
            cut.sort_by(|a, b| theta(*a).total_cmp(&theta(*b)));
            sides[0].push(cut.clone());
            sides[1].push(cut);
        }
        sides.map(|s| Some(Cell(s)))
    }

    fn hull(self) -> Result<PhyHull> {
        let mut points = Vec::<V>::new();
        for p in self.0.into_iter().flatten() {
            if !points.iter().any(|q| q.distance_squared(p) < EPS * EPS) {
                points.push(p);
            }
        }
        ensure!(
            points.len() >= 4 && points.len() <= 256,
            "Вырожденная ячейка разбиения."
        );
        let h = PhyHull::from_points(
            &points
                .iter()
                .map(|p| p.as_vec3().to_array())
                .collect::<Vec<_>>(),
        )?;
        verify_hull(&h)?;
        Ok(h)
    }
}

/// Prefer supporting planes first. For internal planes minimise splitting
/// other faces, especially walls of nearby but unrelated channels.
fn choose(faces: &[Face]) -> Plane {
    let mut candidates: Vec<_> = faces
        .iter()
        .enumerate()
        .map(|(i, f)| (i, f.area()))
        .collect();
    candidates.sort_by(|a, b| b.1.total_cmp(&a.1));
    let mut best = faces[0].plane;
    let mut cost = usize::MAX;
    for &(idx, _) in candidates.iter().take(24) {
        let p = faces[idx].plane;
        let (mut front, mut back, mut split) = (0usize, 0usize, 0usize);
        for f in faces {
            match p.side(&f.p) {
                1 => front += 1,
                2 => back += 1,
                3 => split += 1,
                _ => {}
            }
        }
        if front == 0 && split == 0 {
            return p;
        }
        let score = split * 64 + front.abs_diff(back);
        if score < cost {
            best = p;
            cost = score;
        }
    }
    best
}

/// If two drilled surfaces meet, the bisectors of adjoining tangent
/// planes sometimes agree along an entire seam. Splitting on those
/// common planes *first* keeps one bore from fragmenting the other.
fn seams(mesh: &Mesh) -> Vec<Plane> {
    let mut edges = std::collections::BTreeMap::new();
    let mut votes = std::collections::BTreeMap::new();
    for &f in &mesh.faces {
        let n = mesh.normal(f);
        for (u, v) in crate::polygon::edges(&f) {
            if let Some(other) = edges.remove(&(v, u)) {
                if n.dot(other) > 0.95 {
                    continue;
                }
                let mut normal = (n - other).normalize();
                let first = normal
                    .to_array()
                    .into_iter()
                    .find(|x| x.abs() > 0.001)
                    .unwrap();
                if first < 0. {
                    normal = -normal;
                }
                let d = normal.dot(mesh.points[u as usize]);
                let key = (normal.extend(d) * 1000.).round().as_ivec4().to_array();
                let group = votes.entry(key).or_insert((0usize, V::ZERO, 0.0));
                group.0 += 1;
                group.1 += normal;
                group.2 += d;
            } else {
                edges.insert((u, v), n);
            }
        }
    }
    let mut groups: Vec<_> = votes.into_values().filter(|(k, _, _)| *k >= 6).collect();
    groups.sort_by_key(|g| std::cmp::Reverse(g.0));
    groups
        .into_iter()
        .take(3)
        .map(|(_, sum, d)| Plane {
            n: sum.normalize(),
            d: d / sum.length(),
        })
        .collect()
}

pub fn partition(mesh: &Mesh, limit: usize) -> Result<Vec<PhyHull>> {
    let extra = if mesh.faces.len() <= 2500 {
        seams(mesh)
    } else {
        Vec::new()
    };
    if !extra.is_empty()
        && let Ok(parts) = split_by_faces(mesh, limit, &extra)
    {
        return Ok(parts);
    }
    split_by_faces(mesh, limit, &[])
}

fn split_by_faces(mesh: &Mesh, limit: usize, extra: &[Plane]) -> Result<Vec<PhyHull>> {
    ensure!(
        mesh.faces.len() <= 2500,
        "Слишком много граней для разбиения по плоскостям."
    );
    let faces: Vec<Face> = mesh
        .faces
        .iter()
        .map(|&f| {
            let p = mesh.tri(f);
            let n = mesh.normal(f);
            Face {
                plane: Plane { n, d: n.dot(p[0]) },
                p: p.to_vec(),
            }
        })
        .collect();
    let mut todo = vec![(Cell::block(mesh), faces, extra)];
    let mut hulls = Vec::new();
    let mut budget = 800000usize;
    while let Some((cell, faces, planes)) = todo.pop() {
        if faces.len() > budget || hulls.len() > limit {
            bail!("Превышен бюджет разбиения по плоскостям.");
        }
        budget -= faces.len();
        let (plane, rest) = if let Some((&p, rest)) = planes.split_first() {
            (p, rest)
        } else {
            (choose(&faces), planes)
        };
        let mut children = [Vec::new(), Vec::new()];
        for f in faces {
            match plane.side(&f.p) {
                1 => children[1].push(f),
                2 => children[0].push(f),
                3 => {
                    for (dst, p) in children.iter_mut().zip(plane.split(&f.p)) {
                        if p.len() >= 3 {
                            dst.push(Face { plane: f.plane, p });
                        }
                    }
                }
                _ => {}
            }
        }
        for (i, (cell, child)) in cell.split(plane).into_iter().zip(children).enumerate() {
            let Some(cell) = cell else {
                continue;
            };
            if !child.is_empty() {
                todo.push((cell, child, rest));
            } else if i == 0 && planes.is_empty() {
                // Outward normals: the unsplit back leaf is solid.
                // A zero-size sliver can disappear after float conversion.
                // The aggregate volume check below catches actual lost parts.
                if let Ok(h) = cell.hull() {
                    hulls.push(h);
                }
            }
        }
    }
    ensure!(
        !hulls.is_empty() && hulls.len() <= limit,
        "Слишком сложная граница детали."
    );
    let got: f64 = hulls.iter().map(volume).sum();
    ensure!(
        (got / mesh.volume() - 1.).abs() < 0.0005,
        "После отсечения плоскостями изменился объём модели."
    );
    Ok(hulls)
}

#[test]
fn intersecting_channels() {
    let input = crate::stl::parse(include_bytes!("../tests/fixtures/elbow.stl")).unwrap();
    let h = partition(&input.mesh, 192).unwrap();
    let vol: f64 = h.iter().map(volume).sum();
    println!("{} hulls and {vol} volume", h.len());
    assert!((vol / input.mesh.volume() - 1.).abs() < 0.0001);
}
