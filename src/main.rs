#![cfg_attr(windows, windows_subsystem = "windows")]

#[cfg(any(windows, test))]
mod pages;

use anyhow::{Context, Result, bail, ensure};
use std::path::{Path, PathBuf};
use stl_mdl::{Material, Settings, Size, output::batch};

const HELP: &str = r#"STL → MDL / Garry's Mod
stl-mdl --cli [--out DIR] [--size HU | --scale HU_PER_UNIT] [--mass KG]
        [--material auto|metal|plastic|wood|rubber] FILE.stl [FILE.stl ...]
"#;

fn default_target(file: &Path) -> PathBuf {
    file.parent().unwrap_or(Path::new(".")).join("STL-MDL")
}

fn run_cli(args: Vec<std::ffi::OsString>) -> Result<()> {
    let mut args = args.into_iter();
    let mut files = Vec::new();
    let mut out = None;
    let mut settings = Settings::default();
    while let Some(arg) = args.next() {
        let mut next = || args.next().context("Укажите значение параметра.");
        match arg.to_str() {
            Some("--cli") => {}
            Some("--help" | "-h") => {
                println!("{HELP}");
                return Ok(());
            }
            Some("--out" | "-o") => out = Some(PathBuf::from(next()?)),
            Some("--size") => settings.size = Size::Longest(next()?.to_string_lossy().parse()?),
            Some("--scale") => settings.size = Size::Factor(next()?.to_string_lossy().parse()?),
            Some("--mass") => settings.mass_kg = Some(next()?.to_string_lossy().parse()?),
            Some("--material") => {
                settings.material = match next()?.to_str() {
                    Some("auto") => Material::Auto,
                    Some("metal") => Material::Metal,
                    Some("plastic") => Material::Plastic,
                    Some("wood") => Material::Wood,
                    Some("rubber") => Material::Rubber,
                    _ => bail!("Неизвестный материал.\n{HELP}"),
                }
            }
            Some(s) if s.starts_with('-') => bail!("Неизвестный параметр {s}\n{HELP}"),
            _ => files.push(PathBuf::from(arg)),
        }
    }
    ensure!(!files.is_empty(), "{HELP}");
    let mut reports = Vec::new();
    let dir = out.unwrap_or_else(|| default_target(&files[0]));
    let path = batch(
        &files,
        &dir,
        settings,
        |_, _| {},
        |i, result| match result {
            Ok((report, _)) => reports.push(report),
            Err(e) => eprintln!("{} — {e:#}", files[i].display()),
        },
    )?;
    for report in &reports {
        println!("{}", serde_json::json!({"addon":path,"report":report}));
    }
    ensure!(
        reports.len() == files.len(),
        "Не все файлы удалось преобразовать."
    );
    Ok(())
}

fn main() -> Result<()> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    #[cfg(windows)]
    if args.iter().all(|s| !s.to_string_lossy().starts_with('-')) {
        return gui::run(args.into_iter().map(PathBuf::from).collect());
    }
    run_cli(args)
}

#[cfg(windows)]
mod gui;
