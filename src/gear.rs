//! Measure a periodic tooth profile directly from the section. These probes
//! are retained through compilation so we can test the actual binary PHY.
use crate::polygon::{Loop, area, edges, inside, segment_dist2};
use glam::{DVec2 as P, DVec3 as V};
use std::f64::consts::TAU;

#[derive(Clone, Debug)]
pub struct Probe {
    pub point: V,
    pub solid: bool,
}

#[derive(Clone, Debug)]
pub struct Gear {
    pub center: P,
    pub teeth: usize,
    pub internal: bool,
    pub outer: f64,
    pub depth: f64,
    pub bore_radius: Option<f64>,
    pub min_width: f64,
    pub probes: Vec<Probe>,
}

fn angle(p: P) -> f64 {
    p.y.atan2(p.x).rem_euclid(TAU)
}

/// For a spur gear the outside boundary is periodic with one crest and
/// valley per pitch. Use the area centroid of just that boundary. An odd
/// number of teeth, spokes and an off-centre keyway do not bias the axis.
pub fn detect(loops: &[Loop], z: f64) -> Option<Gear> {
    detect_ring(loops, z, false).or_else(|| {
        // On a ring gear the periodic boundary encloses air. Only accept
        // a nested ring, never a second disconnected solid.
        (loops.len() == 2 && inside(&loops[0], loops[1][0])).then(|| detect_ring(loops, z, true))?
    })
}

fn detect_ring(loops: &[Loop], z: f64, internal: bool) -> Option<Gear> {
    let outer = loops.get(usize::from(internal))?;
    if outer.len() < 10 {
        return None;
    }
    let center = edges(outer)
        .map(|(a, b)| (a + b) * a.perp_dot(b))
        .sum::<P>()
        / (6. * area(outer));
    let (low, high) = outer
        .iter()
        .map(|p| p.distance(center))
        .fold((f64::INFINITY, 0f64), |(lo, hi), r| (lo.min(r), hi.max(r)));
    if low <= 1e-4 || high - low < 0.08 || !center.is_finite() {
        return None;
    }
    let radius = (low + high) * 0.5;
    let mut hits = Vec::new();
    for (a, b) in edges(outer) {
        let (a, b) = (a - center, b - center);
        if (a.length() > radius) == (b.length() > radius) {
            continue;
        }
        // Exact circle/line intersection, including near-radial flanks.
        let d = b - a;
        let delta = a.dot(d).powi(2) - d.length_squared() * (a.length_squared() - radius * radius);
        let t = (-a.dot(d) + delta.max(0.).sqrt().copysign(b.length() - a.length()))
            / d.length_squared();
        hits.push(angle(a + d * t.clamp(0., 1.)));
    }
    let teeth = hits.len() / 2;
    if !(5..=256).contains(&teeth)
        || hits.len() != teeth * 2
        || low >= high * (std::f64::consts::PI / teeth as f64).cos() - 0.02
    {
        return None;
    }
    hits.sort_by(f64::total_cmp);
    let pitch = TAU / (teeth as f64);
    let mut prev = None;
    let mut min_width = f64::INFINITY;
    let mut probes = Vec::new();
    for i in 0..hits.len() {
        let a = hits[i];
        let width = (hits[(i + 1) % hits.len()] - a).rem_euclid(TAU);
        let period = (hits[(i + 2) % hits.len()] - a).rem_euclid(TAU);
        if (period / pitch - 1.).abs() > 0.17 || width < pitch * 0.075 {
            return None;
        }
        min_width = min_width.min(width * radius);
        let sample = |part: f64| center + P::from_angle(a + width * part) * radius;
        let solid = inside(outer, sample(0.5)) != internal;
        if prev == Some(solid) {
            return None;
        }
        prev = Some(solid);
        // The middle and both shoulders must agree. Checking a single point
        // per pitch would allow an arbitrarily narrow tooth to pass.
        for f in [0.24, 0.5, 0.76] {
            let pt = sample(f);
            let in_stock = inside(&loops[0], pt) && !loops.iter().skip(1).any(|l| inside(l, pt));
            if in_stock != solid {
                return None;
            }
            probes.push(Probe {
                point: pt.extend(z),
                solid,
            });
        }
    }
    let bore_radius = loops.iter().skip(1).find(|l| inside(l, center)).map(|l| {
        edges(l)
            .map(|(a, b)| segment_dist2(center, a, b))
            .fold(f64::INFINITY, f64::min)
            .sqrt()
    });
    if let Some(r) = bore_radius {
        for k in 0..12 {
            let pt = center + P::from_angle(k as f64 * TAU / 12.) * r * 0.90;
            probes.push(Probe {
                point: pt.extend(z),
                solid: false,
            });
        }
        probes.push(Probe {
            point: center.extend(z),
            solid: false,
        });
    }
    Some(Gear {
        center,
        teeth,
        internal,
        outer: high,
        depth: high - low,
        bore_radius,
        min_width,
        probes,
    })
}
