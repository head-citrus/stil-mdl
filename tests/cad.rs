//! All coordinates below are from the construction solids in
//! tools/test_fixtures.py. Query the actual IVP leaves decoded from .phy.
use glam::DVec3 as V;
use std::f64::consts::TAU;
use std::path::Path;
use stl_mdl::{Settings, convert, output::Bundle, physics};

fn compile(name: &str) -> Bundle {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("tests/fixtures/{name}.stl"));
    let b =
        convert(&path, Settings::default(), |_| {}).unwrap_or_else(|e| panic!("{name} -- {e:#}"));
    assert!(b.report.volume_difference_percent.unwrap() < 3.0, "{name}");
    assert!(b.report.hulls <= physics::MAX_HULLS);
    assert_eq!(b.scene.hulls.len(), b.report.hulls);
    assert!(
        !b.report.warnings.iter().any(|s| s.contains("перекрыт")),
        "{name}"
    );
    if name != "sphere" {
        assert!(b.report.hulls > 1 && b.report.verified_probes > 0, "{name}");
    }
    b
}

fn solid(b: &Bundle, point: V) -> bool {
    let p = point * b.report.hu_per_stl_unit;
    b.scene
        .hulls
        .iter()
        .any(|h| physics::contains(h, p, 0.00005))
}

fn drill(b: &Bundle, r: f64, degrees: f64, center: V, half_length: f64, crossing: bool) {
    let (s, c) = degrees.to_radians().sin_cos();
    let axis = V::new(s, 0., c);
    let tangent = V::new(c, 0., -s);
    for z in -8..=8 {
        let o = center + axis * (half_length * z as f64 / 8.);
        assert!(!solid(b, o), "{} blocked at {o}", b.id);
        for i in 0..32 {
            let (y, x) = (TAU * i as f64 / 32.).sin_cos();
            let radial = (x * tangent + y * V::Y) * r;
            let inner = o + radial * 0.91;
            assert!(!solid(b, inner), "{} blocked at {inner}", b.id);
            let outer = o + radial * 1.10;
            if !crossing || (o - center).length() > r * 1.1 {
                assert!(solid(b, outer), "{} missing wall at {outer}", b.id);
            }
        }
    }
}

#[test]
fn angled_bores_and_small_diameter() {
    drill(&compile("tilt"), 7.5, 32., V::ZERO, 10., false);
    drill(&compile("wide"), 20., 23., V::ZERO, 5., false);
    let part = compile("small");
    assert!(part.report.dimensions_hu[0] > 100.);
    drill(&part, 0.65, -28., V::new(-18., 8., 0.), 14., false);
    let part = compile("three");
    for (r, tilt, x) in [(9., 25., -25.), (4., -14., 2.), (8., 21., 26.)] {
        drill(&part, r, tilt, V::X * x, 10., false);
    }
}

#[test]
fn crossed_and_parallel_passages() {
    let part = compile("elbow");
    drill(&part, 6., 90., V::ZERO, 48., true);
    drill(&part, 6., 0., V::ZERO, 13., true);
    let part = compile("plate");
    for (r, x) in [(12., -22.), (1., 20.), (4., 0.)] {
        drill(&part, r, 0., V::X * x, 13., false);
    }
}

#[test]
fn closed_shells_retain_interior_and_walls() {
    for name in ["chamber", "cavity", "closed", "spherical"] {
        let part = compile(name);
        assert_eq!(part.report.internal_shells, 1);
        for axis in [V::X, -V::X, V::Y, -V::Y, V::Z, -V::Z] {
            for i in 0..=6 {
                assert!(!solid(&part, axis * i as f64), "{name}");
            }
            let extent = V::new(49., 29., 13.) * axis;
            assert!(solid(&part, extent), "{name} {extent}");
        }
    }
}

#[test]
fn blind_holes_keep_their_bottom() {
    for (name, degrees) in [("blind", 30f64), ("blindz", 0f64)] {
        let (s, c) = degrees.to_radians().sin_cos();
        let axis = V::new(s, 0., c);
        let bottom = V::new(-12., 0., 30.) - 30. * axis;
        let part = compile(name);
        for y in [-7., 0., 7.] {
            assert!(solid(&part, bottom + V::Y * y - axis * 0.1));
            assert!(!solid(&part, bottom + V::Y * y + axis * 0.1));
        }
    }
}
#[test]
fn shoulders_hubs_and_solid_ball() {
    let step = compile("step");
    drill(&step, 9., 0., V::ZERO, 11., false);
    assert!(!solid(&step, V::new(22., 0., 6.)));
    assert!(solid(&step, V::new(16., 0., 6.)));
    assert!(solid(&step, V::new(22., 0., 4.)));
    let boss = compile("boss");
    drill(&boss, 4., 0., V::new(22., 7., 0.), 20., false);
    assert!(!solid(&boss, V::new(0., 0., 12.)));
    let tube = compile("tube");
    // Only 3 units of material on this wall.
    for i in 0..100 {
        let (s, c) = (i as f64 * TAU / 100.).sin_cos();
        let d = V::new(c, s, 0.);
        assert!(!solid(&tube, d * 31.7));
        assert!(solid(&tube, d * 32.3));
        assert!(solid(&tube, d * 34.7));
    }
    let sphere = compile("sphere");
    assert_eq!(sphere.report.hulls, 1);
    assert!(solid(&sphere, V::ZERO));
    assert!(!solid(&sphere, V::splat(30.)));
}

#[test]
fn square_and_round_socket_walls() {
    // At 45 degrees the square protrudes outside the cylinder. On the axes
    // the cylinder protrudes outside the square. Check both kinds of wall.
    for name in ["socket", "sealed_socket"] {
        let b = compile(name);
        assert!(b.report.volume_difference_percent.unwrap() < 0.001);
        for i in 0..360 {
            let (s, c) = (i as f64).to_radians().sin_cos();
            let ray = V::new(c, s, 0.);
            let r = (12. / s.abs().max(c.abs())).max(15.);
            for z in [0.2, 8., 15.9] {
                assert!(!solid(&b, ray * (r - 0.01) + V::Z * z));
                assert!(solid(&b, ray * (r + 0.01) + V::Z * z));
            }
        }
        if name == "socket" {
            assert!(!solid(&b, V::new(7.99, 0., -23.)));
            assert!(solid(&b, V::new(8.01, 0., -23.)));
            assert!(solid(&b, V::new(11., 0., -0.01)));
        } else {
            assert!(solid(&b, V::Z * 16.01));
            assert!(!solid(&b, -V::Z * 15.99));
        }
    }
}

#[test]
fn high_resolution_sealed_void() {
    let b = compile("dense_void");
    for i in 0..500 {
        let z = 2. * (i as f64 + 0.5) / 500. - 1.;
        let (s, c) = (i as f64 * 2.39996323).sin_cos();
        let r = (1. - z * z).sqrt();
        let ray = V::new(r * c, r * s, z);
        assert!(!solid(&b, ray * 16.9));
        assert!(solid(&b, ray * 17.5));
    }
}

#[test]
fn helical_and_arc_teeth_follow_stl_through_height() {
    for (name, n) in [("helix", 20), ("arc", 16)] {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("examples/{name}.stl"));
        let b = convert(&path, Settings::default(), |_| {}).unwrap();
        assert_eq!(b.report.teeth, Some(n));
        assert!(b.report.volume_difference_percent.unwrap() < 0.6);
        for k in 0..=32 {
            let t = 0.001 + 0.998 * k as f64 / 32.;
            let phase = if name == "helix" {
                -10. * t
            } else {
                13. * (t * TAU / 2.).sin()
            };
            let o = V::Z * ((t - 0.5) * 18.);
            let radial = |angle: f64| {
                let (s, c) = angle.sin_cos();
                V::new(c, s, 0.)
            };
            for j in 0..n {
                let pitch = TAU / n as f64;
                let a = phase.to_radians() + pitch * j as f64;
                for d in [-0.18, 0., 0.18] {
                    let r = 2. * n as f64;
                    assert!(
                        solid(&b, o + radial(a + d * pitch) * r),
                        "{name} tooth {j} at {t}"
                    );
                    assert!(
                        !solid(&b, o + radial(a + (d + 0.5) * pitch) * r),
                        "{name} gap {j} at {t}"
                    );
                }
                assert!(solid(&b, o + radial(a) * (2. * n as f64 + 3.75)));
                assert!(!solid(
                    &b,
                    o + radial(a + pitch * 0.5) * (2. * n as f64 - 4.75)
                ));
                assert!(!solid(&b, o + radial(a) * 7.94));
                assert!(solid(&b, o + radial(a) * 8.06));
            }
        }
    }
}
