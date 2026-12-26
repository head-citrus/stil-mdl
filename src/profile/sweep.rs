//! Track each tooth through measured STL sections. The rim moves independently
//! of the hub: twisting the entire section would also twist keys and bores.
use super::{Cut, Layer, prism, slice};
use crate::{
    gear::{self, Gear, Probe},
    mesh::Mesh,
    physics::{verify_hull, volume},
    polygon::{self, Loop, edges, segment_dist2},
};
use anyhow::{Context, Result, ensure};
use glam::{DVec2 as P, DVec3 as V};
use mdlc::phy::PhyHull;
use std::f64::consts::TAU;

struct Section {
    z: f64,
    gear: Gear,
    axes: Vec<P>,
    teeth: Vec<Loop>,
    root: f64,
}

fn measure(mesh: &Mesh, z: f64, sample: f64, previous: Option<&Section>) -> Result<Section> {
    let loops = slice(&mesh.points, mesh, sample).context("Разрыв контура венца.")?;
    let gear = gear::detect(&loops, sample).context("Не удалось проследить зубья до торца.")?;
    let ring = &loops[usize::from(gear.internal)];
    let root = if gear.internal {
        gear.outer
    } else {
        edges(ring)
            .map(|(a, b)| segment_dist2(gear.center, a, b))
            .fold(f64::INFINITY, f64::min)
            .sqrt()
    };
    // The middle probe of each solid angular interval marks one tooth.
    let mut axes: Vec<P> = gear.probes[..6 * gear.teeth]
        .chunks_exact(3)
        .filter(|p| p[1].solid)
        .map(|p| p[1].point.truncate() - gear.center)
        .collect();
    if let Some(prev) = previous {
        ensure!(
            prev.axes.len() == axes.len(),
            "Число зубьев меняется по высоте."
        );
        // Cyclic correspondence survives the +/- pi seam, either handedness
        // and changes of direction (arc and herringbone teeth).
        let offset = (0..axes.len())
            .min_by(|&a, &b| {
                let angle = |i: usize| prev.axes[0].angle_to(axes[i]).abs();
                angle(a).total_cmp(&angle(b))
            })
            .unwrap();
        axes.rotate_left(offset);
    }
    let mut teeth = vec![vec![]; gear.teeth];
    // Positive distance from the root always points towards the tip.
    let sign = if gear.internal { -1. } else { 1. };
    let threshold = root + sign * gear.depth * 0.025;
    let on_tooth = |r: f64| sign * (r - threshold) >= 0.;
    for (a, b) in edges(ring) {
        let (ra, rb) = (a.distance(gear.center), b.distance(gear.center));
        let add = |p: P, teeth: &mut Vec<Loop>| {
            let dir = p - gear.center;
            let index = axes
                .iter()
                .enumerate()
                .max_by(|(_, x), (_, y)| x.dot(dir).total_cmp(&y.dot(dir)))
                .unwrap()
                .0;
            teeth[index].push(p);
        };
        if on_tooth(ra) {
            add(a, &mut teeth);
        }
        if on_tooth(ra) != on_tooth(rb) {
            let foot = a.lerp(b, (threshold - ra) / (rb - ra));
            add(
                gear.center + (foot - gear.center).normalize() * (root - sign * 0.045),
                &mut teeth,
            );
        }
    }
    ensure!(teeth.iter().all(|t| t.len() >= 3), "Потерян профиль зуба.");
    Ok(Section {
        z,
        gear,
        axes,
        teeth,
        root,
    })
}

// Split first where the actual trajectory bends most. Even a linear helix
// needs multiple hulls because opposing flanks are not coplanar.
fn bands(rows: &[Section], budget: usize) -> Vec<usize> {
    let mut cuts = vec![0, rows.len() - 1];
    while cuts.len() <= budget {
        let mut best = 1.;
        let mut split = None;
        for pair in cuts.windows(2) {
            let (i, j) = (pair[0], pair[1]);
            let (a, b) = (&rows[i], &rows[j]);
            for k in i + 1..j {
                let t = (k - i) as f64 / (j - i) as f64;
                let drift = a.axes[0].lerp(b.axes[0], t).distance(rows[k].axes[0]);
                let twist = a.axes[0].angle_to(b.axes[0]).abs() * 4. * t * (1. - t);
                let score = (drift / 0.033).max(twist / 0.035);
                if score > best {
                    best = score;
                    split = Some(k);
                }
            }
        }
        let Some(k) = split else { break };
        cuts.push(k);
        cuts.sort_unstable();
    }
    cuts
}

// An inward tooth has concave flanks. Lofting it as a single hull
// bridges the recess beside the tip. Split on a chord in tooth-local
// coordinates so the two pieces meet even as the ring twists.
fn flank(s: &Section, index: usize, root: bool) -> Loop {
    let tooth = &s.teeth[index];
    if !s.gear.internal {
        return tooth.clone();
    }
    let dir = s.axes[index].normalize();
    let chord = s.root - s.gear.depth * 0.63;
    let dist = |p: P| (p - s.gear.center).dot(dir) - chord;
    let mut out = vec![];
    for (a, b) in edges(tooth) {
        let (da, db) = (dist(a), dist(b));
        if (da >= 0.) == root {
            out.push(a);
        }
        if (da >= 0.) != (db >= 0.) {
            out.push(a.lerp(b, da / (da - db)));
        }
    }
    out
}

fn loft(a: &Section, b: &Section, index: usize, root: bool, min_tol: f64) -> Result<PhyHull> {
    // At band ends use measured flank points, including tips and fillets.
    // Retry with progressively coarser chords for near-collinear STL edges.
    for tol in [0.003, 0.012, 0.025, 0.05, 0.1]
        .into_iter()
        .filter(|&t| t >= min_tol)
    {
        let points: Vec<_> = [a, b]
            .into_iter()
            .flat_map(|s| {
                polygon::simplify(&flank(s, index, root), tol)
                    .into_iter()
                    .map(move |p| p.extend(s.z).as_vec3().to_array())
            })
            .collect();
        if let Ok(h) = PhyHull::from_points(&points)
            && verify_hull(&h).is_ok()
        {
            return Ok(h);
        }
    }
    anyhow::bail!("Не удалось собрать выпуклый сегмент зуба.")
}

// A round bore admits a better partition than arbitrary triangulation.
// Send each measured bore edge radially to the root, so contacts on the
// shaft are supported by substantial sectors instead of thin slivers.
// A linearly tapered root (bevel gear) can share the same stationary bore.
fn sectors(loops: &[Loop], rows: &[Section]) -> Result<Vec<PhyHull>> {
    ensure!(loops.len() == 2, "Нужен один осевой канал.");
    let mid = &rows[rows.len() / 2];
    let center = mid.gear.center;
    let bore = mid.gear.bore_radius.context("Канал вне центра.")?;
    ensure!(
        loops[1]
            .iter()
            .all(|p| (p.distance(center) - bore).abs() < 0.02 * bore),
        "Фигурный канал."
    );
    let mut ring = polygon::simplify(&loops[1], 0.014_f64.min(0.002 * bore));
    if polygon::area(&ring) < 0. {
        ring.reverse();
    }
    let mut output = Vec::new();
    for (a, b) in edges(&ring) {
        let start = (a - center).normalize();
        let angle = start.angle_to(b - center);
        ensure!(angle > 0. && angle < 1., "Сложный контур канала.");
        let n = (angle / 0.042).ceil() as usize;
        let mut points = Vec::new();
        for row in [&rows[0], rows.last().unwrap()] {
            let outer = (0..=n).map(|k| {
                center + P::from_angle(angle * k as f64 / n as f64).rotate(start) * row.root
            });
            for p in [a, b].into_iter().chain(outer) {
                points.push(p.extend(row.z).as_vec3().to_array());
            }
        }
        let h = PhyHull::from_points(&points)?;
        verify_hull(&h)?;
        output.push(h);
    }
    Ok(output)
}

pub(super) fn build(mesh: &Mesh, layers: &[Layer], shift: V, limit: usize) -> Result<Cut> {
    let mut hulls = Vec::new();
    let mut probes = Vec::<Probe>::new();
    let mut gear = None;
    let mut count = 0;
    let mut rims = Vec::new();
    for l in layers {
        let mut loops: Vec<Loop> = l
            .loops
            .iter()
            .map(|r| r.iter().map(|p| *p - shift.truncate()).collect())
            .collect();
        if let Some(g) = &l.gear {
            let mut rows = Vec::new();
            const STEPS: usize = 32;
            for k in 0..=STEPS {
                let z = l.lo + (l.hi - l.lo) * k as f64 / STEPS as f64;
                let eps = ((l.hi - l.lo) * 0.00005).max(0.0001);
                let sample = if k == STEPS { z - eps } else { z + eps };
                let row = measure(mesh, z, sample, rows.last())?;
                ensure!(
                    row.gear.teeth == g.teeth && row.gear.internal == g.internal,
                    "Не совпали контуры зубьев."
                );
                probes.extend_from_slice(&row.gear.probes);
                rows.push(row);
            }
            let reference = &rows[STEPS / 2];
            if gear.is_none() {
                gear = Some(reference.gear.clone());
            }
            let (bottom, top) = (rows[0].root, rows[STEPS].root);
            ensure!(
                rows.iter().enumerate().all(|(i, row)| {
                    let expected = bottom + (top - bottom) * i as f64 / STEPS as f64;
                    (row.root - expected).abs() < 0.12
                }),
                "Нелинейное основание венца."
            );
            if !g.internal
                && let Ok(parts) = sectors(&loops, &rows)
            {
                hulls.extend(parts);
                rims.push(rows);
                continue;
            }
            ensure!(
                (top - bottom).abs() < 0.12,
                "Коническое основание со сложным каналом."
            );
            // Preserve the outside wall of a ring gear. The stationary
            // annulus ends at the roots and only the teeth twist.
            let radius = if g.internal {
                rows.iter().map(|s| s.root).fold(0., f64::max)
            } else {
                rows.iter().map(|s| s.root).fold(f64::INFINITY, f64::min)
            };
            loops[usize::from(g.internal)] = (0..160)
                .map(|i| reference.gear.center + P::from_angle(TAU * i as f64 / 160.) * radius)
                .collect();
            rims.push(rows);
        } else {
            count += 1;
        }
        for p in polygon::partition(&loops, 0.017)? {
            hulls.push(prism(&p, l.lo, l.hi, &|p| p));
        }
    }
    let total: usize = rims
        .iter()
        .map(|r| r[0].gear.teeth * (1 + usize::from(r[0].gear.internal)))
        .sum();
    let budget = limit.saturating_sub(hulls.len()) / total.max(1);
    ensure!(budget >= 2, "Слишком много деталей венца для VPhysics.");
    // Keep the hub intact. First simplify chords, then reduce the
    // number of axial bands. Each pass samples the original sections.
    let base = hulls.len();
    let base_count = count;
    let mut fitted = false;
    for (cap, tol) in [
        (budget, 0.003),
        (budget, 0.025),
        (16, 0.025),
        (14, 0.035),
        (12, 0.05),
        (10, 0.05),
        (8, 0.05),
        (6, 0.1),
        (4, 0.1),
        (3, 0.1),
        (2, 0.1),
    ] {
        hulls.truncate(base);
        count = base_count;
        for rows in &rims {
            let cuts = bands(rows, budget.min(cap));
            for pair in cuts.windows(2) {
                let (a, b) = (&rows[pair[0]], &rows[pair[1]]);
                for tooth in 0..a.gear.teeth {
                    hulls.push(loft(a, b, tooth, false, tol)?);
                    if a.gear.internal {
                        hulls.push(loft(a, b, tooth, true, tol)?);
                    }
                }
                count += 1;
            }
        }
        if crate::physics::fits_debug_mesh(&hulls) {
            fitted = true;
            break;
        }
    }
    ensure!(
        fitted,
        "Слишком сложная коллизия венца для отрисовки в Source."
    );
    let got: f64 = hulls.iter().map(volume).sum();
    ensure!(
        (got / mesh.volume() - 1.).abs() < 0.025,
        "Изменился объём венца."
    );
    Ok(Cut {
        hulls,
        gear,
        probes,
        tol: 0.1,
        layers: count,
        straight: false,
    })
}
