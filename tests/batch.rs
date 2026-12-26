use std::fs;
use stl_mdl::{Settings, output::batch};

#[test]
fn hundred_files_one_addon_and_isolated_failure() {
    let dir = tempfile::tempdir().unwrap();
    let mut files = Vec::new();
    for i in 0..100 {
        let file = dir.path().join(format!("корпус_{i}.stl"));
        fs::write(&file, include_bytes!("fixtures/cavity.stl")).unwrap();
        files.push(file);
    }
    files.insert(5, dir.path().join("bad.stl"));
    let out = dir.path().join("output");
    let mut models = Vec::new();
    let pack = batch(
        &files,
        &out,
        Settings::default(),
        |_, _| {},
        |i, result| {
            if i == 5 {
                assert!(result.is_err());
            } else {
                models.push(result.unwrap().0.model);
            }
        },
    )
    .unwrap();
    assert_eq!(models.len(), 100);
    assert_eq!(fs::read_dir(&out).unwrap().count(), 1);
    assert!(pack.join("addon.json").is_file());
    assert_eq!(
        fs::read_dir(pack.join("models/stl_mdl")).unwrap().count(),
        400
    );
    assert_eq!(
        fs::read_dir(pack.join("materials/models/stl_mdl"))
            .unwrap()
            .count(),
        200
    );
    for model in &models {
        for ext in ["mdl", "phy", "vvd", "dx90.vtx"] {
            assert!(pack.join(model).with_extension(ext).is_file());
        }
    }
    files.reverse();
    let repeat = || batch(&files, &out, Settings::default(), |_, _| {}, |_, _| {});
    assert_eq!(repeat().unwrap(), pack);
    fs::write(pack.join("addon.json"), "user").unwrap();
    assert!(repeat().is_err());
    assert_eq!(fs::read_to_string(pack.join("addon.json")).unwrap(), "user");
}

#[test]
fn preview_then_export_with_independent_settings_and_source_guard() {
    use stl_mdl::{
        Material, Size,
        output::{Job, batch_jobs},
        preview,
    };
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("gear.stl");
    fs::write(&path, include_bytes!("../examples/gear_16.stl")).unwrap();
    let before = preview(&path).unwrap();
    assert!(before.scene.hulls.is_empty());
    assert_eq!(fs::read_dir(dir.path()).unwrap().count(), 1);
    let job = |length, material, game_material: Option<&str>| Job {
        path: path.clone(),
        preview_crc: Some(before.crc),
        settings: Settings {
            size: Size::Longest(length),
            material,
            ..Default::default()
        },
        game_material: game_material.map(String::from),
    };
    let mut jobs = vec![
        job(36., Material::Wood, None),
        job(72., Material::Metal, None),
        job(72., Material::Metal, Some("models/debug/debugwhite")),
        job(72., Material::Metal, Some("../danger")),
        job(25., Material::Plastic, None),
    ];
    jobs[4].preview_crc = Some(!before.crc);
    let mut results = vec![];
    let pack = batch_jobs(&jobs, dir.path(), |_, _| {}, |_, r| results.push(r)).unwrap();
    assert!(results[3].is_err() && results[4].is_err());
    let ok = |i: usize| results[i].as_ref().unwrap();
    assert_eq!(ok(0).0.surface, "wood");
    assert_eq!(ok(1).0.surface, "metal");
    assert_ne!(ok(1).0.model, ok(2).0.model);
    assert_eq!(
        fs::read_dir(pack.join("models/stl_mdl")).unwrap().count(),
        12
    );
    for i in 0..3 {
        let (report, scene) = ok(i);
        let vmt = fs::read_to_string(
            pack.join("materials")
                .join(&report.model)
                .with_extension("vmt"),
        )
        .unwrap();
        assert!(vmt.contains(["wood", "metal", "materials/models/debug/debugwhite.vmt"][i]));
        let span = |pts: Vec<glam::Vec3>| {
            let (lo, hi) = stl_mdl::mesh::bounds(pts.iter().map(|p| p.as_dvec3()));
            (hi - lo).max_element()
        };
        let expected = if i == 0 { 36. } else { 72. };
        assert!((span(scene.positions.clone()) - expected).abs() < 0.001);
        assert!(
            (span(
                scene
                    .hulls
                    .iter()
                    .flat_map(|h| h.vertices.iter().copied().map(glam::Vec3::from_array))
                    .collect()
            ) - expected)
                .abs()
                < 0.05
        );
    }
}

#[test]
fn menu_contains_only_successful_models_and_preserves_existing_exports() {
    use stl_mdl::output::{Job, batch_with_menu};
    let dir = tempfile::tempdir().unwrap();
    let jobs = ["cavity", "missing", "plate"].map(|name| Job {
        path: format!("tests/fixtures/{name}.stl").into(),
        settings: Settings::default(),
        preview_crc: None,
        game_material: None,
    });
    let export = |category| {
        batch_with_menu(
            &jobs,
            dir.path(),
            category,
            &["Корпуса".into(), "Ошибки".into(), "Пластины".into()],
            |_, _| {},
            |i, r| assert_eq!(r.is_err(), i == 1),
        )
        .unwrap()
    };
    let path = export("Детали \"A\"");
    let script = fs::read_dir(path.join("lua/autorun/client"))
        .unwrap()
        .next()
        .unwrap()
        .unwrap()
        .path();
    let lua = fs::read_to_string(script).unwrap();
    assert!(lua.contains(r#"Детали \"A\""#));
    assert!(lua.contains("Корпуса") && lua.contains("Пластины"));
    assert!(!lua.contains("Ошибки"));
    assert_eq!(lua.matches(".mdl\"").count(), 2);
    assert_eq!(path, export("Детали \"A\""));
    assert_ne!(path, export("Другие"));
}
