//! Planar sections with arbitrary nesting. Triangulate once per material
//! island (including holes), then remove diagonals only for convex unions.
use anyhow::{Result, ensure};
use glam::DVec2 as P;
use std::collections::BTreeMap;

pub type Loop = Vec<P>;

pub fn area(ring: &[P]) -> f64 {
    edges(ring).map(|(a, b)| a.perp_dot(b)).sum::<f64>() * 0.5
}

pub fn edges<T: Copy>(ring: &[T]) -> impl Iterator<Item = (T, T)> + '_ {
    ring.iter()
        .copied()
        .zip(ring.iter().copied().cycle().skip(1))
}

pub fn inside(ring: &[P], p: P) -> bool {
    edges(ring).fold(false, |yes, (a, b)| {
        yes ^ ((a.y > p.y) != (b.y > p.y) && (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x > p.x)
    })
}

pub fn segment_dist2(p: P, a: P, b: P) -> f64 {
    let v = b - a;
    if v.length_squared() < 1e-22 {
        return p.distance_squared(a);
    }
    p.distance_squared(a + v * ((p - a).dot(v) / v.length_squared()).clamp(0., 1.))
}

/// Iterative Douglas-Peucker for closed loops, split at a long chord.
/// Bounds the maximum chord deviation, including the final wrap-around edge.
pub fn simplify(ring: &[P], tol: f64) -> Loop {
    let n = ring.len();
    if n <= 3 {
        return ring.to_vec();
    }
    let far = (1..n)
        .max_by(|&a, &b| {
            ring[0]
                .distance_squared(ring[a])
                .total_cmp(&ring[0].distance_squared(ring[b]))
        })
        .unwrap();
    let mut keep = vec![false; n];
    keep[0] = true;
    keep[far] = true;
    let mut todo = vec![(0, far), (far, n)];
    while let Some((a, b)) = todo.pop() {
        let mut max = tol * tol;
        let mut split = a;
        for i in a + 1..b {
            let d = segment_dist2(ring[i], ring[a], ring[b % n]);
            if d > max {
                split = i;
                max = d;
            }
        }
        if split != a {
            keep[split] = true;
            todo.push((a, split));
            todo.push((split, b));
        }
    }
    let ret: Loop = ring
        .iter()
        .copied()
        .zip(keep)
        .filter_map(|(p, ok)| ok.then_some(p))
        .collect();
    if ret.len() < 3 { ring.to_vec() } else { ret }
}

fn convex(ring: &[usize], points: &[P]) -> bool {
    (0..ring.len()).all(|i| {
        let a = points[ring[i]];
        let b = points[ring[(i + 1) % ring.len()]];
        let c = points[ring[(i + 2) % ring.len()]];
        (b - a).perp_dot(c - b) >= -1e-9
    })
}

/// Disjoint material islands are handled separately. Every shared edge
/// belongs to two triangles. Merging one pair cannot create a new edge.
/// Keep original ids in the edge list so tie breaking is deterministic.
pub(crate) fn merge(points: &[P], tris: &[usize]) -> Vec<Loop> {
    let mut polys = Vec::new();
    let mut sides = BTreeMap::new();
    let mut cuts = Vec::new();
    for f in tris.chunks_exact(3) {
        let mut tri = f.to_vec();
        let [a, b, c] = [points[f[0]], points[f[1]], points[f[2]]];
        let turn = (b - a).perp_dot(c - a);
        if turn.abs() < 1e-11 {
            continue;
        }
        if turn < 0. {
            tri.swap(0, 1);
        }
        for (u, v) in edges(&tri) {
            if let Some(other) = sides.remove(&(v, u)) {
                cuts.push((
                    points[u].distance_squared(points[v]),
                    polys.len(),
                    other,
                    u,
                    v,
                ));
            } else {
                sides.insert((u, v), polys.len());
            }
        }
        polys.push(tri);
    }
    cuts.sort_by(|a, b| b.0.total_cmp(&a.0));
    // The owner map tracks original triangle ids after a join.
    let mut parent: Vec<usize> = (0..polys.len()).collect();
    let root = |mut i: usize, parent: &[usize]| {
        while parent[i] != i {
            i = parent[i];
        }
        i
    };
    for (_, left, right, u, v) in cuts {
        let (i, j) = (root(left, &parent), root(right, &parent));
        if i == j {
            continue;
        }
        let (a, b) = (&polys[i], &polys[j]);
        if a.len() + b.len() > 122 {
            continue;
        }
        let Some(k) = a.iter().position(|&x| x == v) else {
            continue;
        };
        let Some(l) = b.iter().position(|&x| x == u) else {
            continue;
        };
        if a[(k + a.len() - 1) % a.len()] != u || b[(l + b.len() - 1) % b.len()] != v {
            continue;
        }
        let joined: Vec<_> = a
            .iter()
            .cycle()
            .skip(k)
            .take(a.len() - 1)
            .chain(b.iter().cycle().skip(l).take(b.len() - 1))
            .copied()
            .collect();
        if convex(&joined, points) {
            parent[j] = i;
            polys[i] = joined;
            polys[j].clear();
        }
    }
    polys
        .into_iter()
        .filter(|r| !r.is_empty())
        .map(|r| {
            let p: Loop = r.into_iter().map(|i| points[i]).collect();
            simplify(&p, 0.000002)
        })
        .collect()
}

pub(crate) fn parents(loops: &[Loop]) -> Vec<Option<usize>> {
    // Caller orders loops by decreasing area. The last containing loop
    // encountered is the immediate parent, independent of input winding.
    (0..loops.len())
        .map(|i| (0..i).rev().find(|&j| inside(&loops[j], loops[i][0])))
        .collect()
}

fn intersects(a: P, b: P, c: P, d: P) -> bool {
    if a.max(b).cmplt(c.min(d)).any() || c.max(d).cmplt(a.min(b)).any() {
        return false;
    }
    (b - a).perp_dot(c - a) * (b - a).perp_dot(d - a) <= 0.
        && (d - c).perp_dot(a - c) * (d - c).perp_dot(b - c) <= 0.
}

fn check_loops(loops: &[Loop]) -> Result<()> {
    let mut sides = Vec::new();
    for (i, l) in loops.iter().enumerate() {
        for (k, (a, b)) in edges(l).enumerate() {
            sides.push((a.x.min(b.x), a.x.max(b.x), a, b, i, k));
        }
    }
    sides.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (n, &(_, end, a, b, i, k)) in sides.iter().enumerate() {
        for &(start, _, c, d, j, l) in &sides[n + 1..] {
            if start > end {
                break;
            }
            if i == j && (k.abs_diff(l) == 1 || k.abs_diff(l) + 1 == loops[i].len()) {
                continue;
            }
            ensure!(!intersects(a, b, c, d), "Пересечение контуров в сечении.");
        }
    }
    Ok(())
}

pub fn partition(loops: &[Loop], tol: f64) -> Result<Vec<Loop>> {
    ensure!(
        !loops.is_empty() && loops.len() <= 1024,
        "Недопустимое число контуров."
    );
    let original = parents(loops);
    // Limit the error relative to each individual contour. Using the
    // overall span alone can turn a pin bore into a four-sided opening.
    // The final tiers allow a coarser fit for perforated plates.
    let rings: Vec<_> = loops
        .iter()
        .map(|l| {
            let (lo, hi) = l
                .iter()
                .fold((P::INFINITY, P::NEG_INFINITY), |(lo, hi), &p| {
                    (lo.min(p), hi.max(p))
                });
            let fraction = if tol < 0.3 { 0.011 } else { 0.040 };
            let local = (hi - lo).min_element() * fraction;
            simplify(l, tol.min(local))
        })
        .collect();
    ensure!(
        rings.iter().map(Vec::len).sum::<usize>() <= 16000,
        "Слишком сложное сечение."
    );
    check_loops(&rings)?;
    ensure!(
        parents(&rings) == original,
        "При упрощении изменилось расположение отверстий."
    );
    // Parity, not winding, distinguishes an island in a hole from a hole.
    let mut material = vec![true; loops.len()];
    let mut out = Vec::new();
    for (i, ring) in rings.iter().enumerate() {
        if let Some(p) = original[i] {
            material[i] = !material[p];
        }
        if !material[i] {
            continue;
        }
        let mut points = ring.clone();
        let mut holes = Vec::new();
        let mut expected = area(ring).abs();
        for (j, hole) in rings.iter().enumerate().skip(i + 1) {
            if original[j] == Some(i) {
                holes.push(points.len());
                points.extend_from_slice(hole);
                expected -= area(hole).abs();
            }
        }
        let coords: Vec<_> = points.iter().flat_map(|p| p.to_array()).collect();
        let tris = earcutr::earcut(&coords, &holes, 2)?;
        let polys = merge(&points, &tris);
        let got: f64 = polys.iter().map(|r| area(r)).sum();
        ensure!(
            expected > 0. && (got - expected).abs() < expected * 0.00001 + 0.000001,
            "Разбиение изменило площадь сечения."
        );
        out.extend(polys);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn square(r: f64) -> Loop {
        vec![P::new(-r, -r), P::new(r, -r), P::new(r, r), P::new(-r, r)]
    }
    #[test]
    fn nested_and_disconnected() {
        let mut outer = square(10.);
        outer.reverse();
        let other = square(1.).into_iter().map(|p| p + P::splat(22.)).collect();
        let polys = partition(&[outer, square(5.), square(2.), other], 0.001).unwrap();
        assert!((polys.iter().map(|p| area(p)).sum::<f64>() - 320.).abs() < 1e-6);
        for p in &polys {
            assert!(!inside(p, P::new(4.0, 0.)));
            assert!(convex(&(0..p.len()).collect::<Vec<usize>>(), p));
        }
    }
}
