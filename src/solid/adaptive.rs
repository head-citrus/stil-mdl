//! Cut complex castings on their own wall planes. Stop subdividing only
//! where a convex piece clears the independent samples from the input.
use super::{Cell, EPS, Face, Plane};
use crate::{gear::Probe, mesh::Mesh, physics};
use anyhow::{Result, ensure};
use glam::DVec3 as V;
use mdlc::phy::PhyHull;
use parry3d::{
    query::{PointQuery, Ray, RayCast},
    shape::TriMesh,
};

fn choose(faces: &[Face]) -> Plane {
    let mut largest = faces
        .iter()
        .map(|f| (f.area(), f.plane))
        .collect::<Vec<_>>();
    let n = largest.len().min(12);
    largest.select_nth_unstable_by(n - 1, |a, b| b.0.total_cmp(&a.0));
    let mut best = f64::INFINITY;
    let mut result = largest[0].1;
    for &(area, plane) in &largest[..n] {
        let (mut front, mut back, mut split) = (0usize, 0usize, 0usize);
        for f in faces {
            match plane.side(&f.p) {
                1 => front += 1,
                2 => back += 1,
                3 => split += 1,
                _ => (),
            }
        }
        let cost =
            (front.abs_diff(back) as f64 + split as f64 * 8. + 1.) / area.max(EPS).powf(0.25);
        if cost < best {
            result = plane;
            best = cost;
        }
    }
    result
}

fn inside(mesh: &Mesh, tree: &TriMesh, p: V) -> bool {
    let dir = glam::Vec3::new(0.809, 0.493, 0.321).normalize();
    let ray = Ray::new(p.as_vec3(), dir);
    tree.cast_local_ray_and_get_normal(&ray, 190., false)
        .is_some_and(|h| {
            mesh.normal(mesh.faces[h.subshape as usize])
                .dot(dir.as_dvec3())
                > 0.
        })
}

// Face-normal rays can miss the open end of a skew or intersecting
// passage. Reject bridges also by testing the interior of a proposed
// hull against the original solid, away from numerical boundary noise.
fn supported(h: &PhyHull, mesh: &Mesh, tree: &TriMesh) -> bool {
    let points = || {
        h.vertices
            .iter()
            .map(|&v| glam::Vec3::from_array(v).as_dvec3())
    };
    let center = points().sum::<V>() / h.vertices.len() as f64;
    let ok = |p: V| inside(mesh, tree, p) || tree.distance_to_local_point(p.as_vec3(), false) < 0.4;
    ok(center) && (physics::volume(h) < 1. || points().all(|p| ok(center.lerp(p, 0.65))))
}

fn candidate(
    mesh: &Mesh,
    tree: &TriMesh,
    cell: &Cell,
    faces: &[Face],
    solid: &[V],
) -> Option<PhyHull> {
    let mut points = Vec::new();
    let mut corners = Vec::<V>::new();
    for &p in cell.0.iter().flatten() {
        if corners.iter().any(|q| q.distance_squared(p) < EPS * EPS) {
            continue;
        }
        corners.push(p);
        if inside(mesh, tree, p) || tree.distance_to_local_point(p.as_vec3(), false) < 0.00005 {
            points.push(p.as_vec3());
        }
    }
    points.extend(solid.iter().map(|p| p.as_vec3()));
    points.extend(faces.iter().flat_map(|f| f.p.iter().map(|p| p.as_vec3())));
    physics::reduced_hull(&points, 64)
        .or_else(|_| physics::reduced_hull(&points, 32))
        .ok()
}

pub(crate) fn fit(mesh: &Mesh, probes: &[Probe], scale: f64) -> Result<Vec<PhyHull>> {
    let tree = TriMesh::new(
        mesh.points.iter().map(|v| v.as_vec3()).collect(),
        mesh.faces.clone(),
    )?;
    let faces = mesh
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
        .collect::<Vec<_>>();
    let mut air: Vec<V> = probes
        .iter()
        .filter(|q| !q.solid)
        .map(|q| q.point)
        .collect();
    // Protect concave exterior corners and the sides of long bores,
    // where a ray may never reach a facing wall.
    let mut solid = Vec::new();
    for &f in &mesh.faces {
        let [a, b, c] = mesh.tri(f);
        if (b - a).cross(c - a).length() < 0.05 {
            continue;
        }
        let p = (a + b + c) / 3.;
        let n = mesh.normal(f);
        let ray = Ray::new((p + n * 0.0004).as_vec3(), n.as_vec3());
        let inward = Ray::new((p - n * 0.0004).as_vec3(), -n.as_vec3());
        if let Some(t) = tree.cast_local_ray(&inward, 180., false) {
            solid.push(p - n * (t as f64 * 0.42).min(0.35));
        }
        if (b - a).cross(c - a).length() > 4. && tree.cast_local_ray(&ray, 0.65, false).is_none() {
            air.push(p + n * 0.65);
        }
    }
    let mut todo = vec![(Cell::block(mesh), faces, air.clone(), solid)];
    let mut hulls = vec![];
    let mut work = 8_000_000usize;
    let pad = 0.0001 / scale + 0.00005;
    while let Some((cell, faces, air, solid)) = todo.pop() {
        ensure!(
            work > faces.len() + air.len(),
            "Сложное пересечение каналов."
        );
        work -= faces.len() + air.len() + 1;
        if (air.is_empty() || faces.len() <= 256)
            && let Some(h) = candidate(mesh, &tree, &cell, &faces, &solid)
            && !air.iter().any(|&p| physics::contains(&h, p, pad))
            && supported(&h, mesh, &tree)
        {
            hulls.push(h);
            continue;
        }
        let plane = choose(&faces);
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
            let Some(cell) = cell else { continue };
            let sign = if i == 0 { -1. } else { 1. };
            let samples: Vec<_> = air
                .iter()
                .copied()
                .filter(|&p| plane.dist(p) * sign >= -pad)
                .collect();
            if !child.is_empty() {
                let inside = solid
                    .iter()
                    .copied()
                    .filter(|&p| plane.dist(p) * sign >= 0.)
                    .collect();
                todo.push((cell, child, samples, inside));
            } else if i == 0
                && let Ok(h) = cell.hull()
                && !samples.iter().any(|&p| physics::contains(&h, p, pad))
                && supported(&h, mesh, &tree)
            {
                hulls.push(h);
            }
        }
    }
    let mut lost = 0.;
    hulls.retain(|h| {
        let v = physics::volume(h);
        if v > 0.02 && physics::prepare(&mut [h.clone()], &[], scale).is_ok() {
            true
        } else {
            lost += v;
            false
        }
    });
    hulls = merge(hulls, air, pad, scale, mesh, &tree);
    hulls.sort_by(|a, b| physics::volume(b).total_cmp(&physics::volume(a)));
    let mut points = 0;

    let mut count = 0;
    hulls.retain(|h| {
        if count >= physics::MAX_HULLS
            || points + h.vertices.len() > mdlc::phy::MAX_POINTS_PER_SOLID
        {
            lost += physics::volume(h);
            return false;
        }
        count += 1;
        points += h.vertices.len();
        true
    });
    let original = mesh.volume();
    let got = hulls.iter().map(physics::volume).sum::<f64>();
    ensure!(
        lost < original * 0.02 && (got / original - 1.).abs() < 0.12,
        "Не удалось сохранить объём сложной детали."
    );
    Ok(hulls)
}

// Rejoin adjacent leaves only when a new convex hull adds little volume,
// survives IVP rounding and still excludes every nearby clearance probe.
fn merge(
    mut hulls: Vec<PhyHull>,
    mut air: Vec<V>,
    pad: f64,
    scale: f64,
    mesh: &Mesh,
    tree: &TriMesh,
) -> Vec<PhyHull> {
    use crate::{mesh::bounds, physics::volume};
    air.sort_unstable_by(|a, b| a.x.total_cmp(&b.x));
    let vertices = |h: &PhyHull| {
        h.vertices
            .iter()
            .map(|&v| glam::Vec3::from_array(v).as_dvec3())
            .collect::<Vec<_>>()
    };
    let bbox = |h: &PhyHull| bounds(vertices(h).into_iter());
    for tolerance in [0.04, 0.12] {
        hulls.sort_by(|a, b| volume(b).total_cmp(&volume(a)));
        let mut boxes = hulls.iter().map(bbox).collect::<Vec<_>>();
        let mut result = Vec::new();
        while let (Some(h), Some((a, b))) = (hulls.pop(), boxes.pop()) {
            let mut candidates = Vec::new();
            for (i, &(lo, hi)) in boxes.iter().enumerate() {
                if (hi + EPS).cmpge(a).all() && (b + EPS).cmpge(lo).all() {
                    candidates.push(((a + b).distance_squared(lo + hi), i));
                }
            }
            candidates.sort_unstable_by(|u, v| u.0.total_cmp(&v.0));
            let joined = candidates.iter().take(6).any(|&(_, i)| {
                let other = &hulls[i];
                let points: Vec<_> = h.vertices.iter().chain(&other.vertices).copied().collect();
                if points.len() > 64 {
                    return false;
                }
                let Ok(part) = PhyHull::from_points(&points) else {
                    return false;
                };
                let before = volume(&h) + volume(other);
                if (volume(&part) / before - 1.).abs() > tolerance
                    || physics::verify_hull(&part).is_err()
                {
                    return false;
                }
                let (lo, hi) = bbox(&part);
                let first = air.partition_point(|p| p.x < lo.x - pad);
                let last = air.partition_point(|p| p.x <= hi.x + pad);
                if air[first..last].iter().any(|&p| {
                    p.cmpge(lo - pad).all()
                        && p.cmple(hi + pad).all()
                        && physics::contains(&part, p, pad)
                }) {
                    return false;
                }
                if !supported(&part, mesh, tree)
                    || physics::prepare(&mut [part.clone()], &[], scale).is_err()
                {
                    return false;
                }
                hulls[i] = part;
                boxes[i] = (lo, hi);
                true
            });
            if !joined {
                result.push(h);
            }
        }
        hulls = result;
        if hulls.len() < 768 {
            break;
        }
    }
    hulls
}
