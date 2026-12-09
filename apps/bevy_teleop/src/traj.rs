//! Trajectory library: pose samples + key photos, one folder per trajectory.
//!
//! ```text
//! trajectories/T003/traj.json   samples [t,x,y,z,rx,ry,rz,grip], keyframes [{t,label,gate,file}]
//! trajectories/T003/kf00.jpg    key photos (visible light)
//! ```
//!
//! Positions are interpolated on playback. Orientation and the gripper flag are
//! held from the previous sample, so a +/-pi wrap in recorded angles can never
//! be turned into a wrist spin by interpolation.
//!
//! `origin` says which frame the numbers are in: `robot` means the pose came
//! from the arm's measured joints via FK (link7, mm, base frame); `virtual` means the client
//! never saw the arm, so the numbers are relative to an arbitrary zero and must
//! never be sent to a real arm.

use std::fs;
use std::path::{Path, PathBuf};

use serde_json::{Value, json};

pub const FILE: &str = "traj.json";
const SIG_W: usize = 32;
const SIG_H: usize = 24;

#[derive(Clone, Copy, Debug)]
pub struct Sample {
    pub t: f32,
    pub p: [f32; 6],
    pub grip: bool,
}

#[derive(Clone, Debug)]
pub struct Keyframe {
    pub t: f32,
    pub label: String,
    /// Playback waits at this time until the live camera view matches the photo.
    pub gate: bool,
    pub sig: Vec<f32>,
    pub width: usize,
    pub height: usize,
    pub rgb: Vec<u8>,
}

#[derive(Clone, Debug)]
pub struct Trajectory {
    pub samples: Vec<Sample>,
    pub keyframes: Vec<Keyframe>,
    pub robot: bool,
}

#[derive(Clone, Debug)]
pub struct Entry {
    pub name: String,
    pub dir: PathBuf,
    pub duration: f32,
    pub samples: usize,
    pub keyframes: usize,
    pub robot: bool,
}

pub struct NewKeyframe<'a> {
    pub t: f32,
    pub label: String,
    pub gate: bool,
    pub width: usize,
    pub height: usize,
    pub rgb: &'a [u8],
}

impl Trajectory {
    pub fn duration(&self) -> f32 {
        self.samples.last().map(|s| s.t).unwrap_or(0.0)
    }

    pub fn pose_at(&self, t: f32) -> ([f32; 6], bool) {
        let s = &self.samples;
        let Some(first) = s.first() else {
            return ([0.0; 6], false);
        };
        let last = s[s.len() - 1];
        if t <= first.t {
            return (first.p, first.grip);
        }
        if t >= last.t {
            return (last.p, last.grip);
        }
        let i = s.partition_point(|x| x.t <= t);
        let (a, b) = (s[i - 1], s[i]);
        let f = ((t - a.t) / (b.t - a.t).max(1e-6)).clamp(0.0, 1.0);
        let mut p = a.p;
        for k in 0..3 {
            p[k] = a.p[k] + (b.p[k] - a.p[k]) * f;
        }
        (p, a.grip)
    }
}

pub fn library_root() -> PathBuf {
    if let Ok(v) = std::env::var("NERO_TRAJ_DIR") {
        if !v.trim().is_empty() {
            return PathBuf::from(v);
        }
    }
    std::env::current_exe()
        .ok()
        .and_then(|p| p.parent().map(|d| d.join("trajectories")))
        .unwrap_or_else(|| PathBuf::from("trajectories"))
}

pub fn list(root: &Path) -> Vec<Entry> {
    let mut out = Vec::new();
    let Ok(rd) = fs::read_dir(root) else {
        return out;
    };
    for e in rd.flatten() {
        let dir = e.path();
        let Ok(text) = fs::read_to_string(dir.join(FILE)) else {
            continue;
        };
        let Ok(v) = serde_json::from_str::<Value>(&text) else {
            continue;
        };
        let samples = v.get("samples").and_then(Value::as_array);
        out.push(Entry {
            name: e.file_name().to_string_lossy().into_owned(),
            dir,
            duration: samples
                .and_then(|a| a.last())
                .and_then(|r| r.get(0))
                .and_then(Value::as_f64)
                .unwrap_or(0.0) as f32,
            samples: samples.map(|a| a.len()).unwrap_or(0),
            keyframes: v
                .get("keyframes")
                .and_then(Value::as_array)
                .map(|a| a.len())
                .unwrap_or(0),
            robot: v.get("origin").and_then(Value::as_str) == Some("robot"),
        });
    }
    out.sort_by(|a, b| a.name.cmp(&b.name));
    out
}

fn next_name(root: &Path) -> String {
    let mut n = 1u32;
    loop {
        let name = format!("T{n:03}");
        if !root.join(&name).exists() {
            return name;
        }
        n += 1;
    }
}

fn r3(x: f32) -> f64 {
    ((x as f64) * 1000.0).round() / 1000.0
}

pub fn save(
    root: &Path,
    samples: &[Sample],
    kfs: &[NewKeyframe],
    speed: u32,
    robot: bool,
) -> Result<Entry, String> {
    if samples.len() < 2 {
        return Err("need at least 2 samples".into());
    }
    fs::create_dir_all(root).map_err(|e| format!("create {}: {e}", root.display()))?;
    let name = next_name(root);
    let dir = root.join(&name);
    fs::create_dir(&dir).map_err(|e| format!("create {}: {e}", dir.display()))?;
    let result = save_into(&dir, &name, samples, kfs, speed, robot);
    if result.is_err() {
        // Best effort: do not leave a half-written folder behind.
        let _ = fs::remove_dir_all(&dir);
    }
    result
}

fn save_into(
    dir: &Path,
    name: &str,
    samples: &[Sample],
    kfs: &[NewKeyframe],
    speed: u32,
    robot: bool,
) -> Result<Entry, String> {
    let t0 = samples[0].t;
    let duration = samples[samples.len() - 1].t - t0;

    let mut kf_json = Vec::new();
    for (i, k) in kfs.iter().enumerate() {
        let file = format!("kf{i:02}.jpg");
        write_jpeg(&dir.join(&file), k.rgb, k.width, k.height)?;
        kf_json.push(json!({
            "t": r3((k.t - t0).clamp(0.0, duration)),
            "label": k.label,
            "gate": k.gate,
            "file": file,
        }));
    }

    let rows: Vec<Value> = samples
        .iter()
        .map(|s| {
            json!([
                r3(s.t - t0),
                r3(s.p[0]),
                r3(s.p[1]),
                r3(s.p[2]),
                r3(s.p[3]),
                r3(s.p[4]),
                r3(s.p[5]),
                if s.grip { 1 } else { 0 }
            ])
        })
        .collect();

    let created = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    let doc = json!({
        "version": 1,
        "name": name,
        "created": created,
        "speed": speed,
        "origin": if robot { "robot" } else { "virtual" },
        "units": "x,y,z mm; rx,ry,rz rad; t s",
        "duration": r3(duration),
        "columns": ["t", "x", "y", "z", "rx", "ry", "rz", "grip"],
        "samples": rows,
        "keyframes": kf_json,
    });
    // traj.json is written last: a folder without it is ignored by the library.
    let bytes = serde_json::to_vec(&doc).map_err(|e| format!("encode: {e}"))?;
    fs::write(dir.join(FILE), bytes).map_err(|e| format!("write {FILE}: {e}"))?;

    Ok(Entry {
        name: name.to_string(),
        dir: dir.to_path_buf(),
        duration: duration as f32,
        samples: samples.len(),
        keyframes: kfs.len(),
        robot,
    })
}

fn write_jpeg(path: &Path, rgb: &[u8], w: usize, h: usize) -> Result<(), String> {
    if rgb.len() != w * h * 3 {
        return Err(format!("key photo has {} bytes for {w}x{h}", rgb.len()));
    }
    let file = fs::File::create(path).map_err(|e| format!("create {}: {e}", path.display()))?;
    let mut enc =
        image::codecs::jpeg::JpegEncoder::new_with_quality(std::io::BufWriter::new(file), 85);
    enc.encode(rgb, w as u32, h as u32, image::ExtendedColorType::Rgb8)
        .map_err(|e| format!("jpeg {}: {e}", path.display()))
}

/// `with_images` decodes the key photos (needed for playback gating).
pub fn load(dir: &Path, with_images: bool) -> Result<Trajectory, String> {
    let text = fs::read_to_string(dir.join(FILE)).map_err(|e| format!("read {FILE}: {e}"))?;
    let v: Value = serde_json::from_str(&text).map_err(|e| format!("parse {FILE}: {e}"))?;

    let mut samples = Vec::new();
    for row in v
        .get("samples")
        .and_then(Value::as_array)
        .ok_or("no samples array")?
    {
        let a = row.as_array().ok_or("bad sample row")?;
        if a.len() < 8 {
            return Err("sample row has fewer than 8 columns".into());
        }
        let n = |i: usize| a[i].as_f64().map(|x| x as f32).ok_or("non-numeric sample");
        let p = [n(1)?, n(2)?, n(3)?, n(4)?, n(5)?, n(6)?];
        if p.iter().any(|x| !x.is_finite()) {
            return Err("non-finite pose in trajectory".into());
        }
        samples.push(Sample {
            t: n(0)?,
            p,
            grip: n(7)? > 0.5,
        });
    }
    if samples.len() < 2 {
        return Err("trajectory has fewer than 2 samples".into());
    }
    if samples.windows(2).any(|w| w[1].t < w[0].t) {
        return Err("sample times are not increasing".into());
    }

    let mut keyframes = Vec::new();
    if let Some(arr) = v.get("keyframes").and_then(Value::as_array) {
        for k in arr {
            let mut kf = Keyframe {
                t: k.get("t").and_then(Value::as_f64).unwrap_or(0.0) as f32,
                label: k
                    .get("label")
                    .and_then(Value::as_str)
                    .unwrap_or("kf")
                    .to_string(),
                gate: k.get("gate").and_then(Value::as_bool).unwrap_or(false),
                sig: Vec::new(),
                width: 0,
                height: 0,
                rgb: Vec::new(),
            };
            if with_images {
                if let Some(file) = k.get("file").and_then(Value::as_str) {
                    match fs::read(dir.join(file))
                        .map_err(|e| e.to_string())
                        .and_then(|b| image::load_from_memory(&b).map_err(|e| e.to_string()))
                    {
                        Ok(img) => {
                            let rgb = img.to_rgb8();
                            kf.width = rgb.width() as usize;
                            kf.height = rgb.height() as usize;
                            kf.rgb = rgb.into_raw();
                            kf.sig = signature(&kf.rgb, kf.width, kf.height);
                        }
                        Err(e) => eprintln!("[traj] key photo {file}: {e} (gate disabled)"),
                    }
                }
            }
            keyframes.push(kf);
        }
    }
    keyframes.sort_by(|a, b| a.t.total_cmp(&b.t));

    Ok(Trajectory {
        samples,
        keyframes,
        robot: v.get("origin").and_then(Value::as_str) == Some("robot"),
    })
}

pub fn delete(root: &Path, dir: &Path) -> Result<(), String> {
    if dir.parent() != Some(root) || !dir.join(FILE).is_file() {
        return Err("refusing to delete outside the trajectory library".into());
    }
    for e in fs::read_dir(dir).map_err(|e| e.to_string())?.flatten() {
        let p = e.path();
        if p.is_file() {
            fs::remove_file(&p).map_err(|e| format!("remove {}: {e}", p.display()))?;
        }
    }
    fs::remove_dir(dir).map_err(|e| format!("remove {}: {e}", dir.display()))
}

/// 32x24 grayscale thumbnail, zero-mean and unit-norm, so the dot product of
/// two signatures is a Pearson correlation that ignores overall brightness.
pub fn signature(rgb: &[u8], w: usize, h: usize) -> Vec<f32> {
    if w < SIG_W || h < SIG_H || rgb.len() < w * h * 3 {
        return Vec::new();
    }
    let (cw, ch) = (w / SIG_W, h / SIG_H);
    let mut out = Vec::with_capacity(SIG_W * SIG_H);
    for cy in 0..SIG_H {
        for cx in 0..SIG_W {
            let mut sum = 0u32;
            for sy in 0..4 {
                for sx in 0..4 {
                    let x = cx * cw + sx * cw / 4;
                    let y = cy * ch + sy * ch / 4;
                    let i = (y * w + x) * 3;
                    sum += (rgb[i] as u32 * 30 + rgb[i + 1] as u32 * 59 + rgb[i + 2] as u32 * 11)
                        / 100;
                }
            }
            out.push(sum as f32 / 16.0);
        }
    }
    let mean = out.iter().sum::<f32>() / out.len() as f32;
    let norm = out.iter().map(|v| (v - mean) * (v - mean)).sum::<f32>().sqrt();
    if norm < 1e-3 {
        return vec![0.0; out.len()];
    }
    for v in &mut out {
        *v = (*v - mean) / norm;
    }
    out
}

pub fn similarity(a: &[f32], b: &[f32]) -> f32 {
    if a.is_empty() || a.len() != b.len() {
        return 0.0;
    }
    a.iter().zip(b).map(|(x, y)| x * y).sum::<f32>().clamp(-1.0, 1.0)
}
