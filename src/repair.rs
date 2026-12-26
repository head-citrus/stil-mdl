//! Repair planar end caps on CAD gears and collapsed faces left by LOD simplification.
use crate::{
    mesh::{Face, Input, Mesh, Topology, bounds},
    polygon::{self, Loop, edges},
};
use anyhow::{Context, Result, ensure};
use std::collections::{BTreeMap, HashMap};

/// Some exporters cap the outside and the shaft independently with two
/// overlapping fans. Their signed volumes cancel, but a renderer still draws
/// both disks. Trace the end edges of the side walls instead. The vertex IDs
/// are reused, so rebuilding the annulus cannot introduce cracks at its rim.
pub fn gear_caps(input: &mut Input) -> Result<()> {
    let m = &input.mesh;
    let (lo, hi) = bounds(m.points.iter().copied());
    let mut faces = Vec::new();
    for (z, sign) in [(lo.z, -1.), (hi.z, 1.)] {
        let on_plane = |i: u32| (m.points[i as usize].z - z).abs() < 0.00006;
        let is_cap = |f: Face| f.into_iter().all(on_plane);
        if !m
            .faces
            .iter()
            .any(|&f| is_cap(f) && m.normal(f).z * sign < 0.)
        {
            continue;
        }
        let mut next = BTreeMap::new();
        for &face in &m.faces {
            if is_cap(face) {
                continue;
            }
            for (a, b) in edges(&face) {
                if on_plane(a) && on_plane(b) {
                    ensure!(next.insert(b, a).is_none(), "Разветвлённый край торца.");
                }
            }
        }
        let mut rings = Vec::new();
        while let Some((&start, _)) = next.first_key_value() {
            let mut ids = Vec::new();
            let mut i = start;
            loop {
                ids.push(i);
                i = next.remove(&i).context("Разрыв края торца.")?;
                if i == start {
                    break;
                }
            }
            ensure!(ids.len() >= 3, "Вырожденный контур торца.");
            let xy: Loop = ids
                .iter()
                .map(|&i| m.points[i as usize].truncate())
                .collect();
            rings.push((polygon::area(&xy), xy, ids));
        }
        ensure!(!rings.is_empty(), "Нет контура торца.");
        rings.sort_by(|a, b| b.0.abs().total_cmp(&a.0.abs()));
        let (areas, loops, ids): (Vec<_>, Vec<_>, Vec<_>) = rings.into_iter().collect();
        let parents = polygon::parents(&loops);
        let mut cap = Vec::new();
        for (i, &area) in areas.iter().enumerate() {
            if area * sign <= 0. {
                continue;
            }
            let mut points = ids[i].clone();
            let mut holes = Vec::new();
            for j in i + 1..loops.len() {
                if parents[j] == Some(i) {
                    ensure!(areas[j] * sign < 0., "Некорректное вложение стенок.");
                    holes.push(points.len());
                    points.extend_from_slice(&ids[j]);
                }
            }
            let xy: Vec<_> = points
                .iter()
                .flat_map(|&id| m.points[id as usize].truncate().to_array())
                .collect();
            let tris = earcutr::earcut(&xy, &holes, 2)?;
            for t in tris.chunks_exact(3) {
                let mut f = [points[t[0]], points[t[1]], points[t[2]]];
                if m.normal(f).z * sign < 0. {
                    f.swap(0, 1);
                }
                cap.push(f);
            }
        }
        if faces.is_empty() {
            faces = m.faces.clone();
        }
        faces.retain(|&f| !is_cap(f));
        faces.extend(cap);
    }
    if !faces.is_empty() {
        let mut rebuilt = m.piece(&faces);
        let mut topology = Topology::default();
        rebuilt.orient(&mut topology)?;
        ensure!(
            topology.boundary == 0
                && topology.non_manifold == 0
                && (rebuilt.volume() / m.volume() - 1.).abs() < 0.0001,
            "При восстановлении торцов изменилась форма модели."
        );
        topology.repaired += input.topology.repaired;
        topology.discarded = input.topology.discarded;
        input.mesh = rebuilt;
        input.topology = topology;
    }
    Ok(())
}

/// Meshopt can collapse a narrow strip to three distinct collinear points.
/// Use exactly the 32-bit coordinates that the engine receives. Re-triangulate
/// across the long edge without moving a vertex, leaving the PHY untouched.
pub fn render_faces(mesh: &mut Mesh) -> Result<()> {
    for p in &mut mesh.points {
        *p = p.as_vec3().as_dvec3();
    }
    let flat = |points: &[glam::DVec3], f: Face| {
        let [a, b, c] = f.map(|i| points[i as usize].as_vec3());
        (b - a).cross(c - a).length_squared() == 0.
    };
    // Distinct CAD vertices may round to the same Source position.
    // Remove only triangles with a zero-length edge at export precision.
    mesh.faces.retain(|&f| {
        let [a, b, c] = f.map(|i| mesh.points[i as usize]);
        a != b && b != c && c != a
    });
    ensure!(
        !mesh.faces.is_empty(),
        "Сетка исчезла при округлении координат."
    );
    let collapsed: Vec<_> = mesh
        .faces
        .iter()
        .enumerate()
        .filter_map(|(i, &f)| flat(&mesh.points, f).then_some(i))
        .collect();
    if collapsed.is_empty() {
        return Ok(());
    }
    let mut adjacent = HashMap::with_capacity(mesh.faces.len() * 3);
    for (i, f) in mesh.faces.iter().enumerate() {
        for e in edges(f) {
            adjacent.insert(e, i);
        }
    }
    // A flat neighbour may itself need a diagonal flip first.
    let mut pending = collapsed;
    let mut budget = mesh.faces.len().saturating_mul(8);
    while !pending.is_empty() {
        budget = budget
            .checked_sub(pending.len())
            .context("Слишком длинная цепочка узких граней.")?;
        let count = pending.len();
        let mut retry = Vec::new();
        for i in pending {
            let f = mesh.faces[i];
            if !flat(&mesh.points, f) {
                continue;
            }
            let length = |(a, b): (u32, u32)| {
                mesh.points[a as usize].distance_squared(mesh.points[b as usize])
            };
            let (a, b) = edges(&f)
                .max_by(|&u, &v| length(u).total_cmp(&length(v)))
                .unwrap();
            let c = f
                .into_iter()
                .find(|&v| v != a && v != b)
                .context("Совпали вершины треугольника.")?;
            let &j = adjacent
                .get(&(b, a))
                .context("Вырожденное граничное ребро.")?;
            let g = mesh.faces[j];
            let d = g
                .into_iter()
                .find(|&v| v != a && v != b)
                .context("Повреждено соседнее ребро.")?;
            let normal = mesh.normal(g);
            let replacement = [[a, d, c], [d, b, c]];
            if adjacent.contains_key(&(c, d))
                || adjacent.contains_key(&(d, c))
                || !replacement
                    .iter()
                    .all(|&t| !flat(&mesh.points, t) && mesh.normal(t).dot(normal) > 0.999)
            {
                retry.push(i);
                continue;
            }
            for e in edges(&f).chain(edges(&g)) {
                adjacent.remove(&e);
            }
            for (k, t) in [i, j].into_iter().zip(replacement) {
                mesh.faces[k] = t;
                for e in edges(&t) {
                    adjacent.insert(e, k);
                }
            }
        }
        ensure!(
            retry.len() < count,
            "Не удалось восстановить узкие грани после округления."
        );
        pending = retry;
    }
    Ok(())
}

#[test]
fn repairs_dependent_slivers_and_rounded_edges() {
    use glam::DVec3 as V;
    // The short flat triangle needs the adjoining longer one repaired first.
    let mut mesh = Mesh {
        points: vec![
            V::ZERO,
            V::X,
            2. * V::X,
            3. * V::X,
            V::Y,
            V::X * (1. + 1e-10),
        ],
        faces: vec![[2, 0, 1], [0, 2, 3], [0, 3, 4], [1, 5, 4]],
    };
    render_faces(&mut mesh).unwrap();
    assert_eq!(mesh.faces.len(), 3);
    for f in mesh.faces {
        let [a, b, c] = f.map(|i| mesh.points[i as usize]);
        assert_eq!((b - a).cross(c - a), V::Z);
    }
}
