//! Record / playback logic without any Bevy types, so it can be unit-tested.
//!
//! `Recorder` samples the tool pose at a fixed rate and collects key photos.
//! `Player` walks a trajectory in time. A key photo marked `gate` is a trigger:
//! the player stops at that time until the live camera view matches the photo
//! (or the operator skips it), then continues.

use std::path::Path;
use std::sync::Arc;

use crate::traj::{self, Entry, Keyframe, NewKeyframe, Sample, Trajectory};

pub const REC_HZ: f32 = 20.0;
pub const MAX_REC_S: f32 = 600.0;
pub const MAX_PHOTOS: usize = 16;
/// Similarity must stay above the threshold this long before a gate opens.
pub const GATE_HOLD_S: f32 = 0.5;

pub struct Photo {
    pub t: f32,
    pub label: String,
    pub width: usize,
    pub height: usize,
    pub rgb: Vec<u8>,
}

pub struct Recorder {
    pub robot: bool,
    pub speed: u32,
    pub samples: Vec<Sample>,
    pub photos: Vec<Photo>,
    t: f32,
    next: f32,
}

impl Recorder {
    pub fn start(robot: bool, speed: u32, pose: [f32; 6], grip: bool) -> Self {
        Self {
            robot,
            speed,
            samples: vec![Sample { t: 0.0, p: pose, grip }],
            photos: Vec::new(),
            t: 0.0,
            next: 1.0 / REC_HZ,
        }
    }

    pub fn elapsed(&self) -> f32 {
        self.t
    }

    /// Advance the clock and take the samples that are due. Returns false once
    /// the maximum recording length is reached.
    pub fn tick(&mut self, dt: f32, pose: [f32; 6], grip: bool) -> bool {
        self.t += dt.max(0.0);
        while self.next <= self.t {
            self.samples.push(Sample {
                t: self.next,
                p: pose,
                grip,
            });
            self.next += 1.0 / REC_HZ;
        }
        self.t < MAX_REC_S
    }

    /// Returns the new photo's number (1-based), or None if it was rejected.
    pub fn add_photo(&mut self, width: usize, height: usize, rgb: Vec<u8>) -> Option<usize> {
        if self.photos.len() >= MAX_PHOTOS || rgb.len() != width * height * 3 {
            return None;
        }
        let n = self.photos.len() + 1;
        self.photos.push(Photo {
            t: self.t,
            label: format!("K{n}"),
            width,
            height,
            rgb,
        });
        Some(n)
    }

    /// Largest distance (mm) the tool moved away from its first sample.
    pub fn max_travel_mm(&self) -> f32 {
        let Some(first) = self.samples.first() else {
            return 0.0;
        };
        self.samples
            .iter()
            .map(|s| {
                ((s.p[0] - first.p[0]).powi(2)
                    + (s.p[1] - first.p[1]).powi(2)
                    + (s.p[2] - first.p[2]).powi(2))
                .sqrt()
            })
            .fold(0.0, f32::max)
    }

    /// Takes `&mut self` so a failed save (disk full, bad path) keeps the
    /// recording in memory and the operator can retry.
    pub fn save(&mut self, root: &Path) -> Result<Entry, String> {
        // Close the trajectory at the exact stop time so the duration is real.
        if let Some(last) = self.samples.last().copied() {
            if last.t < self.t {
                self.samples.push(Sample { t: self.t, ..last });
            }
        }
        let kfs: Vec<NewKeyframe> = self
            .photos
            .iter()
            .map(|p| NewKeyframe {
                t: p.t,
                label: p.label.clone(),
                gate: true,
                width: p.width,
                height: p.height,
                rgb: &p.rgb,
            })
            .collect();
        traj::save(root, &self.samples, &kfs, self.speed, self.robot)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    Running,
    /// Waiting at a key photo for the live view to match.
    Gate,
    Done,
}

pub struct Output {
    pub pose: [f32; 6],
    pub grip: bool,
}

pub struct Player {
    pub traj: Arc<Trajectory>,
    pub t: f32,
    pub phase: Phase,
    pub paused: bool,
    pub thr: f32,
    /// Latest live similarity while waiting at a gate.
    pub sim: Option<f32>,
    next_gate: usize,
    ok_for: f32,
}

impl Player {
    pub fn new(traj: Arc<Trajectory>, thr: f32) -> Self {
        let mut p = Self {
            traj,
            t: 0.0,
            phase: Phase::Running,
            paused: false,
            thr,
            sim: None,
            next_gate: 0,
            ok_for: 0.0,
        };
        p.step_gate();
        p
    }

    pub fn duration(&self) -> f32 {
        self.traj.duration()
    }

    fn next_gate_index(&self) -> Option<usize> {
        (self.next_gate..self.traj.keyframes.len())
            .find(|&i| self.traj.keyframes[i].gate && !self.traj.keyframes[i].sig.is_empty())
    }

    /// The key photo the player is waiting at, or will wait at next.
    pub fn upcoming(&self) -> Option<(usize, &Keyframe)> {
        self.next_gate_index().map(|i| (i, &self.traj.keyframes[i]))
    }

    fn step_gate(&mut self) {
        if let Some(i) = self.next_gate_index() {
            let kt = self.traj.keyframes[i].t;
            if self.t >= kt {
                self.t = kt;
                self.phase = Phase::Gate;
                self.ok_for = 0.0;
                self.sim = None;
                return;
            }
        }
        if self.t >= self.duration() {
            self.t = self.duration();
            self.phase = Phase::Done;
        }
    }

    fn release(&mut self) {
        if let Some(i) = self.next_gate_index() {
            self.next_gate = i + 1;
        }
        self.phase = Phase::Running;
        self.sim = None;
        self.ok_for = 0.0;
        self.step_gate();
    }

    pub fn skip_gate(&mut self) {
        if self.phase == Phase::Gate {
            self.release();
        }
    }

    /// `sim` is the live similarity to the gate photo measured just now, or
    /// `None` when there is no valid measurement (camera stale or missing).
    /// `None` resets the hold timer, so a dropped camera can never open a gate.
    pub fn tick(&mut self, dt: f32, sim: Option<f32>) -> Output {
        if !self.paused {
            match self.phase {
                Phase::Running => {
                    self.t += dt.max(0.0);
                    self.step_gate();
                }
                Phase::Gate => {
                    self.sim = sim;
                    if sim.map_or(false, |s| s >= self.thr) {
                        self.ok_for += dt.max(0.0);
                    } else {
                        self.ok_for = 0.0;
                    }
                    if self.ok_for >= GATE_HOLD_S {
                        self.release();
                    }
                }
                Phase::Done => {}
            }
        }
        let (pose, grip) = self.traj.pose_at(self.t);
        Output { pose, grip }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pattern(w: usize, h: usize, f: impl Fn(usize, usize) -> u8) -> Vec<u8> {
        let mut v = Vec::with_capacity(w * h * 3);
        for y in 0..h {
            for x in 0..w {
                let g = f(x, y);
                v.extend_from_slice(&[g, g, g]);
            }
        }
        v
    }

    fn temp_root(tag: &str) -> std::path::PathBuf {
        let d = std::env::temp_dir().join(format!("nero_traj_test_{tag}_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        d
    }

    #[test]
    fn recorder_samples_at_fixed_rate() {
        let mut r = Recorder::start(false, 5, [0.0; 6], false);
        for _ in 0..60 {
            r.tick(1.0 / 60.0, [1.0, 2.0, 3.0, 0.0, 0.0, 0.0], true);
        }
        assert!((r.elapsed() - 1.0).abs() < 1e-3);
        assert!(r.samples.len() >= 20 && r.samples.len() <= 22, "{}", r.samples.len());
        assert!(r.samples.windows(2).all(|w| w[1].t > w[0].t));
        assert_eq!(r.samples[0].p[0], 0.0);
        assert_eq!(r.samples.last().unwrap().p[0], 1.0);
    }

    #[test]
    fn recorder_stops_at_limit_and_caps_photos() {
        let mut r = Recorder::start(false, 5, [0.0; 6], false);
        assert!(r.tick(MAX_REC_S - 1.0, [0.0; 6], false));
        assert!(!r.tick(2.0, [0.0; 6], false));
        for _ in 0..MAX_PHOTOS {
            assert!(r.add_photo(2, 2, vec![0; 12]).is_some());
        }
        assert!(r.add_photo(2, 2, vec![0; 12]).is_none());
        assert!(r.add_photo(2, 2, vec![0; 5]).is_none());
    }

    #[test]
    fn save_load_roundtrip_with_photos() {
        let root = temp_root("rt");
        let mut r = Recorder::start(true, 5, [100.0, 0.0, 200.0, 3.0, 0.0, 0.5], false);
        let a = pattern(64, 48, |x, _| (x * 4) as u8);
        r.tick(0.5, [110.0, 5.0, 200.0, 3.0, 0.0, 0.5], false);
        assert_eq!(r.add_photo(64, 48, a), Some(1));
        r.tick(0.51, [120.0, 10.0, 210.0, 3.0, 0.0, 0.5], true);
        let e = r.save(&root).unwrap();
        assert_eq!(e.name, "T001");
        assert!(e.robot);
        assert_eq!(e.keyframes, 1);
        assert!(e.duration > 1.0 && e.duration < 1.02, "{}", e.duration);

        let list = traj::list(&root);
        assert_eq!(list.len(), 1);
        assert_eq!(list[0].name, "T001");
        assert!(list[0].robot);

        let t = traj::load(&e.dir, true).unwrap();
        assert!(t.robot);
        assert_eq!(t.keyframes.len(), 1);
        assert!(t.keyframes[0].gate);
        assert_eq!(t.keyframes[0].sig.len(), 32 * 24);
        assert!((t.keyframes[0].t - 0.5).abs() < 0.03);
        assert_eq!(t.samples[0].p, [100.0, 0.0, 200.0, 3.0, 0.0, 0.5]);

        let second = Recorder::start(false, 5, [0.0; 6], false);
        let mut second = second;
        second.tick(0.2, [1.0; 6], false);
        let e2 = second.save(&root).unwrap();
        assert_eq!(e2.name, "T002");
        assert!(!e2.robot);
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn interpolation_holds_orientation_and_grip() {
        let t = Trajectory {
            samples: vec![
                Sample { t: 0.0, p: [0.0, 0.0, 0.0, 3.1, 0.0, 0.0], grip: false },
                Sample { t: 1.0, p: [10.0, 20.0, 30.0, -3.1, 0.0, 0.0], grip: true },
            ],
            keyframes: vec![],
            robot: true,
        };
        let (p, g) = t.pose_at(0.5);
        assert!((p[0] - 5.0).abs() < 1e-4 && (p[1] - 10.0).abs() < 1e-4 && (p[2] - 15.0).abs() < 1e-4);
        assert_eq!(p[3], 3.1, "orientation must not be interpolated across the +/-pi wrap");
        assert!(!g);
        let (p, g) = t.pose_at(5.0);
        assert_eq!(p[0], 10.0);
        assert!(g);
        let (p, _) = t.pose_at(-1.0);
        assert_eq!(p[0], 0.0);
    }

    #[test]
    fn similarity_matches_same_scene_and_rejects_other() {
        let a = pattern(640, 480, |x, y| (((x / 40) + (y / 40)) % 2 * 200) as u8 + 20);
        let a_bright = pattern(640, 480, |x, y| ((((x / 40) + (y / 40)) % 2 * 200) as u8 + 20) / 2 + 30);
        let b = pattern(640, 480, |x, y| (((x / 7) * (y / 5)) % 251) as u8);
        let sa = traj::signature(&a, 640, 480);
        let sb = traj::signature(&b, 640, 480);
        let sab = traj::signature(&a_bright, 640, 480);
        assert!(traj::similarity(&sa, &sa) > 0.999);
        assert!(traj::similarity(&sa, &sab) > 0.95, "brightness change must still match");
        assert!(traj::similarity(&sa, &sb) < 0.5);
        assert_eq!(traj::similarity(&sa, &[]), 0.0);
        let flat = pattern(640, 480, |_, _| 77);
        let sf = traj::signature(&flat, 640, 480);
        assert_eq!(traj::similarity(&sf, &sf), 0.0, "a flat image must never count as a match");
    }

    fn traj_with_gate(gate_t: f32, sig: Vec<f32>) -> Arc<Trajectory> {
        Arc::new(Trajectory {
            samples: vec![
                Sample { t: 0.0, p: [0.0; 6], grip: false },
                Sample { t: 2.0, p: [20.0, 0.0, 0.0, 0.0, 0.0, 0.0], grip: false },
            ],
            keyframes: vec![Keyframe {
                t: gate_t,
                label: "K1".into(),
                gate: true,
                sig,
                width: 0,
                height: 0,
                rgb: vec![],
            }],
            robot: true,
        })
    }

    #[test]
    fn player_runs_pauses_and_finishes() {
        let mut p = Player::new(traj_with_gate(1.0, vec![]), 0.85);
        assert_eq!(p.phase, Phase::Running);
        let o = p.tick(1.0, None);
        assert!((o.pose[0] - 10.0).abs() < 1e-3);
        p.paused = true;
        p.tick(1.0, None);
        assert!((p.t - 1.0).abs() < 1e-6, "paused player must not advance");
        p.paused = false;
        p.tick(5.0, None);
        assert_eq!(p.phase, Phase::Done);
        assert_eq!(p.t, 2.0);
    }

    #[test]
    fn gate_waits_for_match_then_releases() {
        let good = vec![0.1f32; 4];
        let mut p = Player::new(traj_with_gate(1.0, good), 0.85);
        p.tick(1.5, None);
        assert_eq!(p.phase, Phase::Gate);
        assert_eq!(p.t, 1.0, "must stop exactly at the photo time");
        for _ in 0..100 {
            p.tick(0.1, None);
        }
        assert_eq!(p.phase, Phase::Gate, "no camera frame: must keep waiting");
        for _ in 0..100 {
            p.tick(0.1, Some(0.6));
        }
        assert_eq!(p.phase, Phase::Gate, "poor match: must keep waiting");
        p.tick(0.1, Some(0.95));
        p.tick(0.1, Some(0.95));
        assert_eq!(p.phase, Phase::Gate, "needs a sustained match");
        p.tick(0.1, Some(0.4));
        for _ in 0..4 {
            p.tick(0.1, Some(0.95));
        }
        assert_eq!(p.phase, Phase::Gate, "a dip resets the hold timer");
        for _ in 0..6 {
            p.tick(0.1, Some(0.95));
        }
        assert_eq!(p.phase, Phase::Running);
        p.tick(5.0, None);
        assert_eq!(p.phase, Phase::Done);
    }

    #[test]
    fn gate_can_be_skipped_and_gate_at_start_blocks_start() {
        let mut p = Player::new(traj_with_gate(0.0, vec![0.1; 4]), 0.85);
        assert_eq!(p.phase, Phase::Gate, "photo at t=0 gates the start");
        p.skip_gate();
        assert_eq!(p.phase, Phase::Running);
        p.skip_gate();
        assert_eq!(p.phase, Phase::Running, "skip outside a gate is a no-op");

        let mut p = Player::new(traj_with_gate(2.0, vec![0.1; 4]), 0.85);
        p.tick(3.0, None);
        assert_eq!(p.phase, Phase::Gate, "photo at the end gates the finish");
        p.skip_gate();
        assert_eq!(p.phase, Phase::Done);
    }

    #[test]
    fn gate_never_opens_on_stale_camera() {
        let mut p = Player::new(traj_with_gate(1.0, vec![0.1; 4]), 0.85);
        p.tick(1.5, None);
        assert_eq!(p.phase, Phase::Gate);
        p.tick(0.4, Some(0.99));
        for _ in 0..50 {
            p.tick(0.1, None);
        }
        assert_eq!(p.phase, Phase::Gate, "losing the camera must not keep a good match alive");
    }

    #[test]
    fn keyframe_without_image_never_blocks() {
        let mut p = Player::new(traj_with_gate(1.0, vec![]), 0.85);
        p.tick(3.0, None);
        assert_eq!(p.phase, Phase::Done);
    }
}
