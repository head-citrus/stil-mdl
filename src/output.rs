use crate::{
    Report,
    readback::Scene,
    source::{self, Source},
};
use anyhow::{Context, Result, ensure};
use std::{
    fs,
    path::{Path, PathBuf},
};

pub struct Bundle {
    pub id: String,
    pub report: Report,
    pub scene: Scene,
    assets: Vec<(String, Vec<u8>)>,
}

fn slug(name: &str) -> String {
    let mut s = String::new();
    for c in name.to_lowercase().chars() {
        let translit = match c {
            'а' => "a",
            'б' => "b",
            'в' => "v",
            'г' => "g",
            'д' => "d",
            'е' | 'э' => "e",
            'ё' => "yo",
            'ж' => "zh",
            'з' => "z",
            'и' => "i",
            'й' => "y",
            'к' => "k",
            'л' => "l",
            'м' => "m",
            'н' => "n",
            'о' => "o",
            'п' => "p",
            'р' => "r",
            'с' => "s",
            'т' => "t",
            'у' => "u",
            'ф' => "f",
            'х' => "kh",
            'ц' => "ts",
            'ч' => "ch",
            'ш' => "sh",
            'щ' => "sch",
            'ы' => "y",
            'ю' => "yu",
            'я' => "ya",
            'ь' | 'ъ' => "",
            c if c.is_ascii_alphanumeric() => {
                s.push(c);
                continue;
            }
            _ if s.ends_with('_') => "",
            _ => "_",
        };
        s.push_str(translit);
    }
    s.truncate(31);
    let clean = s.trim_matches('_');
    if clean.is_empty() {
        "prop".to_string()
    } else {
        clean.to_string()
    }
}

pub(crate) fn model_id(name: &str, hash: u32, surface: &str, factor: f64, mass: f32) -> String {
    let mut crc = crc32fast::Hasher::new();
    crc.update(env!("CARGO_PKG_VERSION").as_bytes());
    crc.update(&hash.to_le_bytes());
    crc.update(name.as_bytes());
    crc.update(surface.as_bytes());
    crc.update(&(factor as f32).to_le_bytes());
    crc.update(&mass.to_le_bytes());
    format!("{}_{:08x}", slug(name), crc.finalize())
}

impl Bundle {
    pub(crate) fn new(id: String, files: Source, report: Report) -> Self {
        let mut assets = Vec::new();
        for (ext, bytes) in [
            ("mdl", files.mdl),
            ("vvd", files.vvd),
            ("dx90.vtx", files.vtx),
            ("phy", files.phy),
        ] {
            assets.push((format!("models/stl_mdl/{id}.{ext}"), bytes));
        }
        assets.push((
            format!("materials/models/stl_mdl/{id}.vmt"),
            match &report.game_material {
                Some(path) => {
                    format!("\"Patch\"\n{{\n    \"include\" \"materials/{path}.vmt\"\n}}\n")
                        .into_bytes()
                }
                None => source::material(&id, report.surface),
            },
        ));
        assets.push((
            format!("materials/models/stl_mdl/{id}.vtf"),
            source::texture(report.rgb),
        ));
        Self {
            id,
            report,
            scene: files.scene,
            assets,
        }
    }

    pub fn save(&self, parent: &Path) -> Result<PathBuf> {
        let mut pack = Pack::new(parent)?;
        pack.add(self)?;
        pack.finish()
    }
}

/// Stage all six assets per model on the destination volume. Keep only the
/// paths in memory between models. A write failure drops the whole staging
/// directory, so no incomplete model is ever published.
struct Pack {
    dir: tempfile::TempDir,
    ids: std::collections::BTreeSet<String>,
    names: Vec<String>,
    menu: std::collections::BTreeMap<String, std::collections::BTreeSet<String>>,
    category: String,
}

impl Pack {
    fn new(parent: &Path) -> Result<Self> {
        fs::create_dir_all(parent)
            .with_context(|| format!("Не удалось создать {}", parent.display()))?;
        let dir = tempfile::Builder::new()
            .prefix(".stl_mdl_")
            .tempdir_in(parent)
            .context("Нет доступа к папке вывода. Выберите доступную папку.")?;
        Ok(Self {
            dir,
            ids: Default::default(),
            names: Vec::new(),
            menu: Default::default(),
            category: String::new(),
        })
    }

    fn put(&mut self, name: &str, bytes: &[u8]) -> Result<()> {
        let path = self.dir.path().join(name);
        if !path.try_exists()? {
            fs::create_dir_all(path.parent().unwrap())?;
            fs::write(&path, bytes).with_context(|| format!("Не удалось записать {name}"))?;
            self.names.push(name.to_string());
        }
        ensure!(
            fs::read(&path)? == bytes,
            "Конфликт имён или ошибка записи {name}."
        );
        Ok(())
    }

    fn add(&mut self, b: &Bundle) -> Result<()> {
        for (name, bytes) in &b.assets {
            self.put(name, bytes)?;
        }
        self.ids.insert(b.id.clone());
        Ok(())
    }

    fn finish(mut self) -> Result<PathBuf> {
        let first = self
            .ids
            .first()
            .context("Нет готовых моделей для сохранения.")?;
        let id = if self.ids.len() == 1 {
            first.clone()
        } else {
            let mut crc = crc32fast::Hasher::new();
            for key in &self.ids {
                crc.update(key.as_bytes());
                crc.update(&[0]);
            }
            format!("pack_{}_{:08x}", self.ids.len(), crc.finalize())
        };
        let id = if self.menu.is_empty() {
            id
        } else {
            // Insert user strings only after expanding the template. Lua and
            // JSON share quote/backslash escapes for printable UTF-8.
            let quote = |name: &str| serde_json::to_string(name).unwrap();
            let mut rows = Vec::new();
            for (name, models) in &self.menu {
                let paths = models
                    .iter()
                    .map(|m| quote(m))
                    .collect::<Vec<_>>()
                    .join(",");
                rows.push(format!("{{name={},models={{{paths}}}}}", quote(name)));
            }
            let groups = format!("{{{}}}", rows.join(","));
            let category = quote(&self.category);
            let hash = crc32fast::hash(format!("{category}{groups}").as_bytes());
            let script = include_str!("spawnmenu.lua")
                .replace("%ID%", &format!("{hash:08x}"))
                .replace("%CATEGORY%", &category);
            let (before, after) = script.split_once("%GROUPS%").unwrap();
            self.put(
                &format!("lua/autorun/client/stl_mdl_{hash:08x}.lua"),
                format!("{before}{groups}{after}").as_bytes(),
            )?;
            format!("{id}_{hash:08x}")
        };
        let addon = serde_json::json!({"title":format!("STL - {id}"),"type":"model","tags":["build"],"ignore":[]});
        self.put("addon.json", &serde_json::to_vec_pretty(&addon)?)?;
        let target = self.dir.path().with_file_name(format!("stl_{id}"));
        if target.try_exists()? {
            for name in &self.names {
                let file = target.join(name);
                ensure!(
                    file.is_file() && fs::read(file)? == fs::read(self.dir.path().join(name))?,
                    "В папке {} уже есть другие файлы. Укажите другую папку вывода.",
                    target.display()
                );
            }
        } else {
            fs::rename(self.dir.path(), &target).context("Не удалось сохранить папку аддона.")?;
        }
        Ok(target)
    }
}

/// One invocation, one addon. Keep the compiler serial (it uses a source
/// cache); hand off only the decoded preview and report to the caller.
pub fn batch(
    files: &[PathBuf],
    parent: &Path,
    settings: crate::Settings,
    progress: impl Fn(usize, crate::Stage),
    completed: impl FnMut(usize, Result<(Report, Scene)>),
) -> Result<PathBuf> {
    let jobs: Vec<_> = files
        .iter()
        .map(|path| Job {
            path: path.clone(),
            settings,
            preview_crc: None,
            game_material: None,
        })
        .collect();
    batch_jobs(&jobs, parent, progress, completed)
}

pub struct Job {
    pub path: PathBuf,
    pub settings: crate::Settings,
    pub preview_crc: Option<u32>,
    pub game_material: Option<String>,
}

/// Keep the order and settings of the editor snapshot. A file replaced
/// on disk since import must not silently export a different model.
pub fn batch_jobs(
    jobs: &[Job],
    parent: &Path,
    progress: impl Fn(usize, crate::Stage),
    completed: impl FnMut(usize, Result<(Report, Scene)>),
) -> Result<PathBuf> {
    batch_with_menu(jobs, parent, "", &[], progress, completed)
}

fn menu_label(value: &str) -> String {
    value
        .trim()
        .chars()
        .filter(|c| !c.is_control())
        .collect::<String>()
        .trim()
        .to_owned()
}

pub fn batch_with_menu(
    jobs: &[Job],
    parent: &Path,
    category: &str,
    groups: &[String],
    progress: impl Fn(usize, crate::Stage),
    mut completed: impl FnMut(usize, Result<(Report, Scene)>),
) -> Result<PathBuf> {
    ensure!(
        groups.is_empty() || groups.len() == jobs.len(),
        "Проверьте подкатегории моделей."
    );
    let mut pack = Pack::new(parent)?;
    pack.category = menu_label(category);
    if pack.category.is_empty() && groups.iter().any(|g| !menu_label(g).is_empty()) {
        pack.category = "STL-MDL".into();
    }
    for (i, job) in jobs.iter().enumerate() {
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            crate::convert_checked(
                &job.path,
                job.settings,
                job.preview_crc,
                job.game_material.as_deref(),
                |stage| progress(i, stage),
            )
        }))
        .unwrap_or_else(|_| Err(anyhow::anyhow!("Ошибка обработки геометрии STL.")));
        match result {
            Ok(b) => {
                progress(i, crate::Stage::Save);
                pack.add(&b)?;
                if !pack.category.is_empty() {
                    let group = groups.get(i).map(|g| menu_label(g)).unwrap_or_default();
                    pack.menu
                        .entry(group)
                        .or_default()
                        .insert(format!("models/stl_mdl/{}.mdl", b.id));
                }
                completed(i, Ok((b.report, b.scene)));
            }
            Err(err) => completed(i, Err(err)),
        }
    }
    pack.finish()
}
