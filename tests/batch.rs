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
