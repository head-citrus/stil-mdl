//! Last-resort partition for irregular solids, scanned surfaces and open STL.
//! Split the actual triangles at cell boundaries. Corners are included only
//! where the surrounding surface encloses them. Never wrap the whole model.
use crate::{
    gear::Probe,
    mesh::{Face, Mesh, bounds},
    physics::{self, MAX_HULLS},
    polygon::edges,
};
use anyhow::{Result, ensure};
use glam::{DVec3 as V, Vec3};
use mdlc::phy::PhyHull;
use parry3d::{
    query::{Ray, RayCast},
    shape::TriMesh,
};

struct Surface<'m> {
    mesh: &'m Mesh,
    tree: TriMesh,
    closed: bool,
}

impl Surface<'_> {
    // At an interior point the first hit is an exit. On an open scan,
    // a ray may escape through a crack, so use a majority of directions.
    fn inside(&self, point: V) -> bool {
        let d = Vec3::new(0.809, 0.493, 0.321).normalize();
        let exit = |dir: Vec3| {
            let ray = Ray::new(point.as_vec3(), dir);
            self.tree
                .cast_local_ray_and_get_normal(&ray, 190., false)
                .is_some_and(|h| {
                    self.mesh
                        .normal(self.mesh.faces[h.subshape as usize])
                        .dot(dir.as_dvec3())
                        > 0.
                })
        };
        if self.closed {
            return exit(d);
        }
        let b = Vec3::new(-d.z, d.x, d.y);
        let c = Vec3::new(d.y, -d.z, d.x);
        [d, -d, b, -b, c, -c]
            .into_iter()
            .filter(|&v| exit(v))
            .count()
            >= 4
    }
}

struct Cell {
    lo: V,
    hi: V,
    faces: Vec<Face>,
    air: Vec<V>,
    depth: usize,
}

impl Cell {
    fn split(self, mesh: &Mesh, channel: Option<V>) -> [Self; 2] {
        let k = (self.hi - self.lo).max_position();
        // On a guided retry put the cut through the obstructed sample.
        // Leave at least a quarter of the cell on each side so refinement
        // still progresses for samples already touching a previous cut.
        let width = self.hi[k] - self.lo[k];
        let mid = channel
            .map(|p| p[k])
            .filter(|&x| x > self.lo[k] + width * 0.25 && x < self.hi[k] - width * 0.25)
            .unwrap_or((self.lo[k] + self.hi[k]) * 0.5);
        let mut left = Vec::new();
        let mut right = Vec::new();
        for f in self.faces {
            let p = mesh.tri(f);
            if p.iter().any(|a| a[k] < mid) {
                left.push(f);
            }
            if p.iter().any(|a| a[k] >= mid) {
                right.push(f);
            }
        }
        let mut low = Vec::new();
        let mut high = Vec::new();
        for p in self.air {
            if p[k] <= mid {
                low.push(p);
            }
            if p[k] >= mid {
                high.push(p);
            }
        }
        let mut a = self.lo;
        let mut b = self.hi;
        a[k] = mid;
        b[k] = mid;
        let depth = self.depth + 1;
        [
            Self {
                lo: self.lo,
                hi: b,
                faces: left,
                air: low,
                depth,
            },
            Self {
                lo: a,
                hi: self.hi,
                faces: right,
                air: high,
                depth,
            },
        ]
    }

    fn corners(&self) -> [V; 8] {
        std::array::from_fn(|i| {
            V::from_array(std::array::from_fn(|k| {
                if i & (1 << k) == 0 {
                    self.lo[k]
                } else {
                    self.hi[k]
                }
            }))
        })
    }

    fn points(&self, surface: &Surface) -> Vec<Vec3> {
        let mut points = Vec::new();
        let mut poly = Vec::with_capacity(10);
        let mut tmp = Vec::with_capacity(10);
        for &face in &self.faces {
            poly.clear();
            poly.extend(surface.mesh.tri(face));
            for k in 0..3 {
                for (sign, value) in [(1., self.lo[k]), (-1., self.hi[k])] {
                    tmp.clear();
                    for (a, b) in edges(&poly) {
                        let da = sign * (a[k] - value);
                        let db = sign * (b[k] - value);
                        if da >= 0. {
                            tmp.push(a);
                        }
                        if da * db < 0. {
                            tmp.push(a.lerp(b, da / (da - db)));
                        }
                    }
                    std::mem::swap(&mut tmp, &mut poly);
                }
            }
            if poly.len() >= 3 {
                points.extend(poly.iter().map(|p| p.as_vec3()));
            }
        }
        if points.is_empty() {
            if surface.inside((self.lo + self.hi) * 0.5) {
                points.extend(self.corners().map(|p| p.as_vec3()));
            }
        } else {
            for p in self.corners() {
                if surface.inside(p) {
                    points.push(p.as_vec3());
                }
            }
        }
        points
    }

    fn blocked_sample(&self, h: &PhyHull, pad: f64) -> Option<V> {
        self.air
            .iter()
            .copied()
            .find(|&p| physics::contains(h, p, pad))
    }
}

fn hull(points: &[Vec3]) -> Option<PhyHull> {
    // Sample supports rather than truncating a dense patch in STL order.
    for n in [80, 44, 24] {
        if let Ok(h) = physics::reduced_hull(points, n) {
            return Some(h);
        }
    }
    None
}

pub fn fit(
    mesh: &Mesh,
    closed: bool,
    probes: &[Probe],
    depth: usize,
    scale: f64,
    guided: bool,
) -> Result<Vec<PhyHull>> {
    let (lo, hi) = bounds(mesh.points.iter().copied());
    let surface = Surface {
        mesh,
        closed,
        tree: TriMesh::new(
            mesh.points.iter().map(|p| p.as_vec3()).collect(),
            mesh.faces.clone(),
        )?,
    };
    let air: Vec<_> = probes
        .iter()
        .filter(|p| !p.solid && p.point.cmpge(lo).all() && p.point.cmple(hi).all())
        .map(|p| p.point)
        .collect();
    let mut todo = vec![Cell {
        lo,
        hi,
        faces: mesh.faces.clone(),
        air,
        depth: 0,
    }];
    let mut parts = Vec::new();
    let mut work = mesh.faces.len().saturating_mul(80).max(500000);
    while let Some(cell) = todo.pop() {
        ensure!(
            work > cell.faces.len(),
            "Слишком много пересекающихся поверхностей."
        );
        work -= cell.faces.len() + 1;
        let refine = cell.depth < depth && !cell.faces.is_empty();
        if refine {
            todo.extend(cell.split(mesh, None));
            continue;
        }
        let mut pts = cell.points(&surface);
        if pts.is_empty() {
            continue;
        }
        let mut candidate = hull(&pts);
        if candidate.is_none() && !closed && !cell.faces.is_empty() {
            // An isolated sheet has no solid interior. Give this patch a
            // small inward thickness so VPhysics can represent it.
            let n = mesh.normal(cell.faces[0]).as_vec3();
            let offset = (cell.hi - cell.lo).min_element().min(0.1) as f32;
            let len = pts.len();
            for i in 0..len {
                pts.push(pts[i] - n * offset);
            }
            candidate = hull(&pts);
        }
        let Some(h) = candidate else { continue };
        if let Some(sample) = cell.blocked_sample(&h, (0.00005 / scale).max(0.0001)) {
            // Refine only where independent STL probes detect a bridge.
            ensure!(
                cell.depth < 36 && parts.len() < MAX_HULLS,
                "Не удалось сохранить узкий канал при разбиении поверхности."
            );
            todo.extend(cell.split(mesh, guided.then_some(sample)));
        } else {
            // Queued cells can be empty. Only emitted solids consume the PHY budget.
            ensure!(parts.len() < MAX_HULLS, "Превышен лимит частей PHY.");
            parts.push(h);
        }
    }
    ensure!(
        !parts.is_empty() && parts.len() <= MAX_HULLS,
        "Не удалось выделить объём из поверхности STL."
    );
    if closed {
        let got: f64 = parts.iter().map(physics::volume).sum();
        ensure!(
            (got / mesh.volume() - 1.).abs() < 0.12,
            "Не удалось сохранить объём при разбиении поверхности."
        );
    }
    Ok(parts)
}

#[test]
fn guided_cut_keeps_channel_samples_on_both_sides() {
    let point = V::new(0.65, 0.2, 0.3);
    let cell = Cell {
        lo: V::ZERO,
        hi: V::new(1., 0.8, 0.7),
        depth: 0,
        faces: vec![],
        air: vec![point, V::ZERO, V::splat(0.7)],
    };
    let [low, high] = cell.split(&Mesh::default(), Some(point));
    assert_eq!(low.hi.x, point.x);
    assert_eq!(high.lo.x, point.x);
    assert_eq!(low.air, vec![point, V::ZERO]);
    assert_eq!(high.air, vec![point, V::splat(0.7)]);
}
