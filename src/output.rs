use crate::{
    Report,
    readback::Scene,
    source::{self, Source},
};
use anyhow::{Context, Result, bail, ensure};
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
    crc.update(surface.as_bytes());
    crc.update(&(factor as f32).to_le_bytes());
    crc.update(&mass.to_le_bytes());
    format!("{}_{:08x}", slug(name), crc.finalize())
}

impl Bundle {
    pub(crate) fn new(id: String, files: Source, report: Report) -> Self {
        let addon = serde_json::json!({"title":format!("STL - {id}"),"type":"model","tags":["build"],"ignore":[]});
        let mut assets = vec![(
            "addon.json".into(),
            serde_json::to_vec_pretty(&addon).unwrap(),
        )];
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
            source::material(&id, report.surface),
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

    /// The source file and the game are never altered by conversion.
    /// Stage on the destination volume, verify the bytes, publish as a
    /// directory. A matching export is idempotent. User edits are kept.
    pub fn save(&self, parent: &Path) -> Result<PathBuf> {
        let target = parent.join(format!("stl_{}", self.id));
        fs::create_dir_all(parent)
            .with_context(|| format!("Не удалось создать {}", parent.display()))?;
        if target.try_exists()? {
            if self.matches(&target)? {
                return Ok(target);
            }
            bail!(
                "В папке {} уже есть другие файлы. Укажите другую папку вывода.",
                target.display()
            );
        }
        let staging = tempfile::Builder::new()
            .prefix(".stl_mdl_")
            .tempdir_in(parent)
            .context("Нет доступа к папке вывода. Выберите доступную папку.")?;
        for (name, bytes) in &self.assets {
            let path = staging.path().join(name);
            fs::create_dir_all(path.parent().unwrap())?;
            fs::write(&path, bytes).with_context(|| format!("Не удалось записать {name}"))?;
        }
        ensure!(
            self.matches(staging.path())?,
            "Ошибка проверки записанных файлов."
        );
        fs::rename(staging.path(), &target).context("Не удалось сохранить папку аддона.")?;
        Ok(target)
    }

    fn matches(&self, dir: &Path) -> Result<bool> {
        for (name, bytes) in &self.assets {
            let path = dir.join(name);
            if !path.is_file()
                || path.metadata()?.len() != bytes.len() as u64
                || fs::read(&path)? != *bytes
            {
                return Ok(false);
            }
        }
        Ok(true)
    }
}
