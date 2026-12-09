//! Local algorithm interface: newline-delimited JSON over TCP, 127.0.0.1 only.
//!
//! A vision or planning program connects (default port 7790) and sends one JSON
//! object per line. Every line gets exactly one JSON line back. Nothing here
//! moves the arm by itself:
//!
//! * `overlay`  boxes / points / text drawn on the visible-light pane. They
//!   expire (`ttl`, default 1.5 s) so a program that dies leaves no stale marks.
//! * `propose`  a path of base-frame waypoints in mm. It is only a *proposal*:
//!   it waits for the operator (Accept button / Enter), expires after
//!   `PROPOSAL_TTL_S`, and then runs through the same guarded playback as a
//!   recorded trajectory (armed, first waypoint within 15 mm of the arm, 25 mm
//!   per-step cut, F2 / Capture abort). Plans are OFF by default: `propose` is
//!   refused unless the app was started with `NERO_ALGO_PLAN=ghost` (an accepted
//!   plan only moves the on-screen ghost) or `NERO_ALGO_PLAN=drive` (it may also
//!   drive the real arm, when armed and aligned).
//! * `state`    the app's latest pose / mode and the outcome of the last plan,
//!   so the program can plan from the live pose.
//!
//! ```text
//! {"type":"overlay","source":"detector","ttl":1.0,
//!  "boxes":[{"x0":100,"y0":80,"x1":260,"y1":240,"label":"board 0.91","color":"green"}],
//!  "points":[{"x":320,"y":240,"label":"grasp"}],
//!  "texts":[{"x":12,"y":24,"text":"2 objects"}]}
//! {"type":"propose","id":"p1","label":"approach board","speed":20,
//!  "waypoints":[[310,0,420],[320,10,380]]}
//! {"type":"state"}   {"type":"clear"}   {"type":"cancel","id":"p1"}   {"type":"ping"}
//! ```

use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use serde_json::{Value, json};

use crate::teach::REC_HZ;
use crate::traj::{Sample, Trajectory};

pub const PROTOCOL: u32 = 1;
pub const DEFAULT_PORT: u16 = 7790;
const MAX_LINE: usize = 64 * 1024;
const MAX_CLIENTS: usize = 4;
pub const MAX_ITEMS: usize = 24;
pub const MAX_WAYPOINTS: usize = 500;
const DEFAULT_TTL: f32 = 1.5;
const MAX_TTL: f32 = 10.0;
/// A plan nobody accepted within this time is dropped: the scene it was made for has moved on.
pub const PROPOSAL_TTL_S: f32 = 30.0;
/// The color image the overlay coordinates refer to.
const IMAGE_W: f32 = 640.0;
const IMAGE_H: f32 = 480.0;
/// A path longer than this is refused, whatever its speed.
const MAX_PATH_MM: f32 = 2000.0;

/// How far an algorithm's plan may go. Anything unrecognised is `Off`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlanMode {
    /// `propose` is refused.
    Off,
    /// Plans can be accepted but only move the on-screen ghost.
    Ghost,
    /// An accepted plan may also drive the real arm (armed, aligned, step-limited).
    Drive,
}

impl PlanMode {
    pub fn parse(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "ghost" | "preview" => Self::Ghost,
            "drive" | "arm" => Self::Drive,
            _ => Self::Off,
        }
    }

    pub fn drive(self) -> bool {
        self == Self::Drive
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Off => "off",
            Self::Ghost => "ghost",
            Self::Drive => "drive",
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Fastest speed a proposal may ask for (mm/s). Faster requests are clamped.
    pub max_speed: f32,
    /// Every waypoint must be within this distance of where the path starts (mm).
    pub max_travel: f32,
    /// Whether plans are accepted at all, and whether they may drive the arm. Default off.
    pub plan: PlanMode,
    /// Seconds a proposal waits for the operator before it is dropped.
    pub proposal_ttl: f32,
}

impl Config {
    pub fn from_env() -> Self {
        let f = |key: &str, default: f32, lo: f32, hi: f32| {
            std::env::var(key)
                .ok()
                .and_then(|v| v.parse::<f32>().ok())
                .filter(|v| v.is_finite())
                .unwrap_or(default)
                .clamp(lo, hi)
        };
        Self {
            max_speed: f("NERO_ALGO_MAX_MM_S", 30.0, 1.0, 100.0),
            max_travel: f("NERO_ALGO_MAX_TRAVEL_MM", 300.0, 10.0, 1000.0),
            plan: PlanMode::parse(&std::env::var("NERO_ALGO_PLAN").unwrap_or_default()),
            proposal_ttl: PROPOSAL_TTL_S,
        }
    }
}

/// Where to listen. NERO_ALGO_PORT: unset = default port, a port number, or off.
/// The host is always loopback; nothing off this machine can connect.
pub fn bind_addr(var: Option<&str>) -> Option<String> {
    let v = var.map(str::trim).unwrap_or("");
    if matches!(v.to_ascii_lowercase().as_str(), "off" | "false" | "no" | "none") {
        return None;
    }
    let port = v.parse::<u16>().ok().filter(|p| *p >= 1024).unwrap_or(DEFAULT_PORT);
    Some(format!("127.0.0.1:{port}"))
}

#[derive(Clone, Debug, PartialEq)]
pub enum Shape {
    /// Corners in 0..1 of the color image, x0 <= x1, y0 <= y1.
    Box { x0: f32, y0: f32, x1: f32, y1: f32 },
    Point { x: f32, y: f32 },
    /// Only the label is drawn, with its top-left corner here.
    Text { x: f32, y: f32 },
}

#[derive(Clone, Debug, PartialEq)]
pub struct Item {
    pub shape: Shape,
    pub label: String,
    pub color: [u8; 3],
}

#[derive(Clone, Debug)]
pub struct Overlay {
    pub items: Vec<Item>,
    pub source: String,
    pub at: Instant,
    pub ttl: Duration,
    /// Changes with every accepted overlay message, so the UI can skip redraws.
    pub seq: u64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Proposal {
    pub id: String,
    pub label: String,
    pub source: String,
    pub waypoints: Vec<[f32; 3]>,
    /// mm/s, already clamped to the configured maximum.
    pub speed: f32,
    /// The requested speed was higher than allowed.
    pub clamped: bool,
    /// Set by the link: grows with every accepted proposal, so a replaced plan is a new plan.
    pub seq: u64,
    /// Path length (mm) and run time (s) at the capped speed.
    pub length_mm: f32,
    pub duration: f32,
}

#[derive(Debug, PartialEq)]
pub enum Msg {
    Overlay {
        items: Vec<Item>,
        source: String,
        ttl: f32,
        truncated: usize,
    },
    Clear,
    Propose(Proposal),
    Cancel(Option<String>),
    State,
    Ping,
}

fn num(v: &Value, key: &str) -> Result<f32, String> {
    let x = v
        .get(key)
        .and_then(Value::as_f64)
        .ok_or_else(|| format!("missing or non-numeric '{key}'"))? as f32;
    if x.is_finite() {
        Ok(x)
    } else {
        Err(format!("'{key}' is not finite"))
    }
}

/// Text safe to show: no control characters, ASCII only, at most `max` chars.
fn clean(s: &str, max: usize) -> String {
    s.chars()
        .filter(|c| !c.is_control())
        // The built-in font has no CJK or accented glyphs; show a plain '?' instead of a box.
        .map(|c| if c.is_ascii() { c } else { '?' })
        .take(max)
        .collect()
}

fn text(v: &Value, key: &str, max: usize) -> String {
    clean(v.get(key).and_then(Value::as_str).unwrap_or(""), max)
}

fn color(name: Option<&str>) -> [u8; 3] {
    match name.unwrap_or("").to_ascii_lowercase().as_str() {
        "red" => [255, 80, 80],
        "yellow" => [255, 220, 60],
        "cyan" => [80, 220, 255],
        "white" => [235, 235, 235],
        "orange" => [255, 160, 50],
        "magenta" => [255, 90, 220],
        _ => [90, 255, 130],
    }
}

/// Parse one protocol line. Never panics; every problem is an `Err` the sender sees.
pub fn parse(line: &str, cfg: &Config) -> Result<Msg, String> {
    let v: Value = serde_json::from_str(line.trim()).map_err(|e| format!("bad JSON: {e}"))?;
    let kind = v
        .get("type")
        .and_then(Value::as_str)
        .ok_or("missing 'type'")?;
    match kind {
        "ping" => Ok(Msg::Ping),
        "state" => Ok(Msg::State),
        "clear" => Ok(Msg::Clear),
        "cancel" => Ok(Msg::Cancel(
            v.get("id").and_then(Value::as_str).map(str::to_owned),
        )),
        "overlay" => parse_overlay(&v),
        "propose" => parse_propose(&v, cfg),
        other => Err(format!("unknown type '{}'", clean(other, 40))),
    }
}

fn parse_overlay(v: &Value) -> Result<Msg, String> {
    let norm = match v.get("space").and_then(Value::as_str).unwrap_or("px") {
        "px" => false,
        "norm" => true,
        other => return Err(format!("space must be 'px' or 'norm', got '{other}'")),
    };
    let (w, h) = if norm {
        (1.0, 1.0)
    } else {
        let w = v.get("w").and_then(Value::as_f64).map_or(IMAGE_W, |x| x as f32);
        let h = v.get("h").and_then(Value::as_f64).map_or(IMAGE_H, |x| x as f32);
        if !(w.is_finite() && h.is_finite() && w >= 1.0 && h >= 1.0) {
            return Err("w and h must be positive".into());
        }
        (w, h)
    };
    let ttl = match v.get("ttl") {
        None => DEFAULT_TTL,
        Some(t) => t
            .as_f64()
            .map(|t| t as f32)
            .ok_or("'ttl' must be a number")?,
    };
    if !ttl.is_finite() || ttl <= 0.0 {
        return Err("ttl must be positive".into());
    }
    let ttl = ttl.min(MAX_TTL);

    let mut items = Vec::new();
    let mut truncated = 0usize;
    let mut push = |item: Item| {
        if items.len() < MAX_ITEMS {
            items.push(item);
        } else {
            truncated += 1;
        }
    };
    let unit = |x: f32, size: f32| (x / size).clamp(0.0, 1.0);

    for (i, b) in v
        .get("boxes")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[])
        .iter()
        .enumerate()
    {
        let (x0, y0, x1, y1) = (
            num(b, "x0").map_err(|e| format!("boxes[{i}]: {e}"))?,
            num(b, "y0").map_err(|e| format!("boxes[{i}]: {e}"))?,
            num(b, "x1").map_err(|e| format!("boxes[{i}]: {e}"))?,
            num(b, "y1").map_err(|e| format!("boxes[{i}]: {e}"))?,
        );
        let (ax, bx) = (unit(x0.min(x1), w), unit(x0.max(x1), w));
        let (ay, by) = (unit(y0.min(y1), h), unit(y0.max(y1), h));
        push(Item {
            shape: Shape::Box { x0: ax, y0: ay, x1: bx, y1: by },
            label: text(b, "label", 40),
            color: color(b.get("color").and_then(Value::as_str)),
        });
    }
    for (i, p) in v
        .get("points")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[])
        .iter()
        .enumerate()
    {
        let (x, y) = (
            num(p, "x").map_err(|e| format!("points[{i}]: {e}"))?,
            num(p, "y").map_err(|e| format!("points[{i}]: {e}"))?,
        );
        push(Item {
            shape: Shape::Point { x: unit(x, w), y: unit(y, h) },
            label: text(p, "label", 40),
            color: color(p.get("color").and_then(Value::as_str)),
        });
    }
    for (i, p) in v
        .get("texts")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[])
        .iter()
        .enumerate()
    {
        let (x, y) = (
            num(p, "x").map_err(|e| format!("texts[{i}]: {e}"))?,
            num(p, "y").map_err(|e| format!("texts[{i}]: {e}"))?,
        );
        let label = text(p, "text", 60);
        if label.is_empty() {
            return Err(format!("texts[{i}]: missing 'text'"));
        }
        push(Item {
            shape: Shape::Text { x: unit(x, w), y: unit(y, h) },
            label,
            color: color(p.get("color").and_then(Value::as_str)),
        });
    }
    Ok(Msg::Overlay {
        items,
        source: text(v, "source", 32),
        ttl,
        truncated,
    })
}

fn parse_propose(v: &Value, cfg: &Config) -> Result<Msg, String> {
    if cfg.plan == PlanMode::Off {
        return Err(
            "plans are disabled; start the app with NERO_ALGO_PLAN=ghost (ghost only) or NERO_ALGO_PLAN=drive"
                .into(),
        );
    }
    let raw = v
        .get("waypoints")
        .and_then(Value::as_array)
        .ok_or("missing 'waypoints'")?;
    if raw.is_empty() {
        return Err("'waypoints' is empty".into());
    }
    if raw.len() > MAX_WAYPOINTS {
        return Err(format!("too many waypoints ({} > {MAX_WAYPOINTS})", raw.len()));
    }
    let mut waypoints = Vec::with_capacity(raw.len());
    for (i, w) in raw.iter().enumerate() {
        let a = w
            .as_array()
            .filter(|a| a.len() == 3)
            .ok_or_else(|| format!("waypoints[{i}] must be [x, y, z] in mm"))?;
        let mut p = [0f32; 3];
        for (k, c) in a.iter().enumerate() {
            let x = c
                .as_f64()
                .map(|x| x as f32)
                .filter(|x| x.is_finite() && x.abs() < 5000.0)
                .ok_or_else(|| format!("waypoints[{i}][{k}] is not a number within +/-5000 mm"))?;
            p[k] = x;
        }
        waypoints.push(p);
    }
    let asked = match v.get("speed") {
        None => 20.0,
        Some(s) => s
            .as_f64()
            .map(|s| s as f32)
            .ok_or("'speed' must be a number")?,
    };
    if !asked.is_finite() || asked <= 0.0 {
        return Err("speed must be a positive number (mm/s)".into());
    }
    let speed = asked.clamp(1.0, cfg.max_speed);
    let id = text(v, "id", 32);
    let mut prop = Proposal {
        id: if id.is_empty() { "p".to_string() } else { id },
        label: text(v, "label", 60),
        source: text(v, "source", 32),
        waypoints,
        speed,
        clamped: asked > cfg.max_speed,
        seq: 0,
        length_mm: 0.0,
        duration: 0.0,
    };
    // A plan the operator could never run is refused to the sender now, not at accept time.
    let traj = build_trajectory(&prop, cfg.max_travel)?;
    prop.duration = traj.duration();
    prop.length_mm = path_len(&prop.waypoints);
    Ok(Msg::Propose(prop))
}

fn path_len(w: &[[f32; 3]]) -> f32 {
    w.windows(2).map(|p| dist(p[0], p[1])).sum()
}

fn looks_like_http(line: &str) -> bool {
    ["GET ", "POST ", "PUT ", "HEAD ", "OPTIONS ", "DELETE ", "PATCH ", "CONNECT "]
        .iter()
        .any(|m| line.starts_with(m))
}

fn dist(a: [f32; 3], b: [f32; 3]) -> f32 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

/// Turn a proposal into a constant-speed trajectory that starts at its first waypoint.
///
/// Nothing here knows where the arm is. Whether the arm may follow is decided
/// when the operator accepts: the first waypoint must be within the same
/// 15 mm of the arm as a recorded trajectory's start, so a plan is written
/// from the live pose (`state`) and never makes the arm jump.
pub fn build_trajectory(p: &Proposal, max_travel: f32) -> Result<Trajectory, String> {
    let mut pts: Vec<[f32; 3]> = p.waypoints.clone();
    // Drop consecutive duplicates so a repeated point does not stall the clock.
    pts.dedup_by(|a, b| dist(*a, *b) < 0.05);
    let origin = pts[0];
    if let Some((i, d)) = pts
        .iter()
        .map(|q| dist(*q, origin))
        .enumerate()
        .find(|(_, d)| *d > max_travel)
    {
        return Err(format!(
            "point {i} is {d:.0} mm from the start (limit {max_travel:.0} mm)"
        ));
    }
    let mut cum = vec![0f32];
    for w in pts.windows(2) {
        cum.push(cum.last().copied().unwrap_or(0.0) + dist(w[0], w[1]));
    }
    let total = *cum.last().unwrap();
    if total < 0.5 {
        return Err("the path has no length".into());
    }
    if total > MAX_PATH_MM {
        return Err(format!("path is {total:.0} mm long (limit {MAX_PATH_MM:.0} mm)"));
    }

    let duration = total / p.speed;
    let n = (duration * REC_HZ).ceil() as usize;
    let mut samples = Vec::with_capacity(n + 2);
    let mut seg = 0usize;
    for k in 0..=n {
        let t = (k as f32 / REC_HZ).min(duration);
        let s = (t * p.speed).min(total);
        while seg + 1 < cum.len() - 1 && cum[seg + 1] < s {
            seg += 1;
        }
        let span = (cum[seg + 1] - cum[seg]).max(1e-6);
        let f = ((s - cum[seg]) / span).clamp(0.0, 1.0);
        let (a, b) = (pts[seg], pts[seg + 1]);
        samples.push(Sample {
            t,
            p: [
                a[0] + (b[0] - a[0]) * f,
                a[1] + (b[1] - a[1]) * f,
                a[2] + (b[2] - a[2]) * f,
                0.0,
                0.0,
                0.0,
            ],
            grip: false,
        });
        if t >= duration {
            break;
        }
    }
    Ok(Trajectory {
        samples,
        keyframes: Vec::new(),
        robot: true,
    })
}

#[derive(Default)]
struct Inner {
    overlay: Option<Overlay>,
    overlay_seq: u64,
    proposal: Option<Proposal>,
    proposal_seq: u64,
    proposal_at: Option<Instant>,
    /// What became of the last plan, for the state reply.
    outcome: String,
    state: Value,
    last_msg: Option<Instant>,
    last_source: String,
    messages: u64,
    rejected: u64,
    last_error: Option<String>,
    bind_error: Option<String>,
    port: u16,
}

/// What the HUD shows.
#[derive(Clone, Debug)]
pub struct Info {
    pub port: u16,
    pub clients: usize,
    pub messages: u64,
    pub rejected: u64,
    pub since_last: Option<f32>,
    pub source: String,
    pub last_error: Option<String>,
    pub bind_error: Option<String>,
    pub overlay_items: usize,
}

/// Why `AlgoLink::take_proposal_seq` did not take a plan.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TakeError {
    /// Nothing is waiting.
    None,
    /// A different plan is waiting now; it is left in place.
    Changed,
    /// The plan waited too long and has been dropped.
    Expired,
}

#[derive(Clone, bevy::prelude::Resource)]
pub struct AlgoLink {
    inner: Arc<Mutex<Inner>>,
    clients: Arc<AtomicUsize>,
    cfg: Config,
}

impl AlgoLink {
    /// `bind` is e.g. `127.0.0.1:7790`; use port 0 in tests. A bind failure is
    /// reported in `info()`, it never stops the app.
    pub fn start(cfg: Config, bind: &str) -> Self {
        let link = Self {
            inner: Arc::new(Mutex::new(Inner {
                state: json!({ "type": "state" }),
                ..Default::default()
            })),
            clients: Arc::new(AtomicUsize::new(0)),
            cfg,
        };
        match TcpListener::bind(bind) {
            Ok(listener) => {
                link.inner.lock().unwrap().port = listener.local_addr().map_or(0, |a| a.port());
                let l = link.clone();
                thread::Builder::new()
                    .name("nero-algo".into())
                    .spawn(move || l.accept_loop(listener))
                    .expect("failed to spawn algorithm thread");
            }
            Err(e) => {
                link.inner.lock().unwrap().bind_error = Some(format!("cannot listen on {bind}: {e}"));
            }
        }
        link
    }

    /// A link with no listener (`NERO_ALGO_PORT=off`).
    pub fn disabled(cfg: Config) -> Self {
        let l = Self {
            inner: Arc::new(Mutex::new(Inner::default())),
            clients: Arc::new(AtomicUsize::new(0)),
            cfg,
        };
        l.inner.lock().unwrap().bind_error = Some("disabled (NERO_ALGO_PORT=off)".into());
        l
    }

    pub fn config(&self) -> Config {
        self.cfg
    }

    pub fn port(&self) -> u16 {
        self.inner.lock().unwrap().port
    }

    /// The overlay if it has not expired.
    pub fn overlay(&self) -> Option<Overlay> {
        let mut g = self.inner.lock().unwrap();
        if g.overlay.as_ref().is_some_and(|o| o.at.elapsed() > o.ttl) {
            g.overlay = None;
        }
        g.overlay.clone()
    }

    /// The waiting proposal and how many seconds it has left.
    pub fn proposal(&self) -> Option<(Proposal, f32)> {
        let mut g = self.inner.lock().unwrap();
        let ttl = self.cfg.proposal_ttl;
        let age = g.proposal_at.map(|t| t.elapsed().as_secs_f32())?;
        if age > ttl {
            g.proposal = None;
            g.proposal_at = None;
            g.outcome = "expired: nobody accepted it in time".into();
            return None;
        }
        g.proposal.clone().map(|p| (p, ttl - age))
    }

    /// Take the plan the operator actually saw, identified by `expected` (`Proposal::seq`).
    /// A plan that was replaced since it was drawn is left waiting and reported as `Changed`.
    pub fn take_proposal_seq(&self, expected: u64) -> Result<Proposal, TakeError> {
        let mut g = self.inner.lock().unwrap();
        let Some(seq) = g.proposal.as_ref().map(|p| p.seq) else {
            return Err(TakeError::None);
        };
        let ttl = self.cfg.proposal_ttl;
        let age = g.proposal_at.map(|t| t.elapsed().as_secs_f32()).unwrap_or(ttl + 1.0);
        if age > ttl {
            g.proposal = None;
            g.proposal_at = None;
            g.outcome = "expired: nobody accepted it in time".into();
            return Err(TakeError::Expired);
        }
        if seq != expected {
            return Err(TakeError::Changed);
        }
        let p = g.proposal.take().expect("checked above");
        g.proposal_at = None;
        Ok(p)
    }

    /// Drop the waiting proposal because the operator declined it.
    pub fn reject_proposal(&self) -> bool {
        let mut g = self.inner.lock().unwrap();
        let had = g.proposal.take().is_some();
        g.proposal_at = None;
        if had {
            g.outcome = "rejected by the operator".into();
        }
        had
    }

    /// Record what happened to a plan (shown by state).
    pub fn set_outcome(&self, why: impl Into<String>) {
        self.inner.lock().unwrap().outcome = why.into();
    }

    pub fn set_state(&self, state: Value) {
        self.inner.lock().unwrap().state = state;
    }

    pub fn info(&self) -> Info {
        let g = self.inner.lock().unwrap();
        Info {
            port: g.port,
            clients: self.clients.load(Ordering::Relaxed),
            messages: g.messages,
            rejected: g.rejected,
            since_last: g.last_msg.map(|t| t.elapsed().as_secs_f32()),
            source: g.last_source.clone(),
            last_error: g.last_error.clone(),
            bind_error: g.bind_error.clone(),
            overlay_items: g.overlay.as_ref().map_or(0, |o| o.items.len()),
        }
    }

    fn accept_loop(&self, listener: TcpListener) {
        for stream in listener.incoming().flatten() {
            if self.clients.load(Ordering::Relaxed) >= MAX_CLIENTS {
                let mut s = stream;
                let _ = writeln!(s, "{}", json!({ "ok": false, "error": "too many clients" }));
                continue;
            }
            self.clients.fetch_add(1, Ordering::Relaxed);
            let me = self.clone();
            let _ = thread::Builder::new().name("nero-algo-conn".into()).spawn(move || {
                me.serve(stream);
                me.clients.fetch_sub(1, Ordering::Relaxed);
            });
        }
    }

    fn serve(&self, stream: TcpStream) {
        let _ = stream.set_nodelay(true);
        let Ok(mut out) = stream.try_clone() else {
            return;
        };
        let hello = json!({
            "ok": true, "type": "hello", "protocol": PROTOCOL,
            "plan_mode": self.cfg.plan.name(),
            "max_speed_mm_s": self.cfg.max_speed,
            "max_travel_mm": self.cfg.max_travel,
            "proposal_ttl_s": self.cfg.proposal_ttl,
            "image": { "w": IMAGE_W, "h": IMAGE_H },
            "overlay_max_items": MAX_ITEMS,
        });
        if writeln!(out, "{hello}").is_err() {
            return;
        }
        let mut reader = BufReader::new(stream);
        loop {
            let mut buf = Vec::new();
            let n = match reader.by_ref().take(MAX_LINE as u64 + 1).read_until(b'\n', &mut buf) {
                Ok(n) => n,
                Err(_) => return,
            };
            if n == 0 {
                return;
            }
            if buf.last() != Some(&b'\n') {
                if buf.len() > MAX_LINE {
                    let _ = writeln!(out, "{}", json!({ "ok": false, "error": "line too long" }));
                }
                // Otherwise the sender closed mid-line: never act on half a message.
                return;
            }
            let reply = match String::from_utf8(buf) {
                Ok(line) if line.trim().is_empty() => continue,
                Ok(line) if looks_like_http(&line) => {
                    // A web page can open a plain TCP request to localhost; this port is not a web server.
                    self.note_rejected("HTTP request refused");
                    let _ = writeln!(
                        out,
                        "{}",
                        json!({ "ok": false, "error": "this is a JSON-lines port, not HTTP" })
                    );
                    return;
                }
                Ok(line) => self.handle_line(&line),
                Err(_) => {
                    self.note_rejected("line is not UTF-8");
                    json!({ "ok": false, "error": "line is not UTF-8" })
                }
            };
            if writeln!(out, "{reply}").is_err() {
                return;
            }
        }
    }

    pub fn handle_line(&self, line: &str) -> Value {
        match parse(line, &self.cfg) {
            Ok(msg) => self.apply(msg),
            Err(e) => {
                self.note_rejected(&e);
                json!({ "ok": false, "error": e })
            }
        }
    }

    fn note_rejected(&self, why: &str) {
        let mut g = self.inner.lock().unwrap();
        g.rejected += 1;
        g.last_error = Some(clean(why, 120));
    }

    fn apply(&self, msg: Msg) -> Value {
        let mut g = self.inner.lock().unwrap();
        g.messages += 1;
        g.last_msg = Some(Instant::now());
        match msg {
            Msg::Ping => json!({ "ok": true, "type": "pong", "protocol": PROTOCOL }),
            Msg::State => {
                let mut s = g.state.clone();
                s["ok"] = json!(true);
                s["proposal_pending"] = json!(g.proposal.is_some());
                s["last_plan"] = json!(g.outcome);
                s
            }
            Msg::Clear => {
                g.overlay = None;
                json!({ "ok": true, "type": "clear" })
            }
            Msg::Cancel(id) => {
                let hit = match (&g.proposal, &id) {
                    (Some(p), Some(want)) => &p.id == want,
                    (Some(_), None) => true,
                    _ => false,
                };
                if hit {
                    g.proposal = None;
                    g.proposal_at = None;
                    g.outcome = "cancelled by the sender".into();
                }
                json!({ "ok": true, "type": "cancel", "cancelled": hit })
            }
            Msg::Overlay { items, source, ttl, truncated } => {
                let n = items.len();
                g.last_source = source.clone();
                g.overlay_seq += 1;
                let seq = g.overlay_seq;
                g.overlay = Some(Overlay {
                    items,
                    source,
                    at: Instant::now(),
                    ttl: Duration::from_secs_f32(ttl),
                    seq,
                });
                json!({ "ok": true, "type": "overlay", "items": n, "truncated": truncated, "ttl": ttl })
            }
            Msg::Propose(mut p) => {
                g.proposal_seq += 1;
                p.seq = g.proposal_seq;
                g.last_source = p.source.clone();
                let reply = json!({
                    "ok": true, "type": "propose", "id": p.id, "points": p.waypoints.len(),
                    "speed_mm_s": p.speed, "speed_clamped": p.clamped,
                    "pending": true, "needs_operator_accept": true,
                    "plan_mode": self.cfg.plan.name(),
                    "replaced": g.proposal.is_some(),
                });
                g.proposal = Some(p);
                g.proposal_at = Some(Instant::now());
                reply
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{BufRead, BufReader, Write};

    fn cfg() -> Config {
        Config { max_speed: 30.0, max_travel: 300.0, plan: PlanMode::Ghost, proposal_ttl: 30.0 }
    }

    fn ok(line: &str) -> Msg {
        parse(line, &cfg()).unwrap_or_else(|e| panic!("{line} -> {e}"))
    }

    fn err(line: &str) -> String {
        parse(line, &cfg()).expect_err(line)
    }

    #[test]
    fn overlay_pixels_become_unit_coordinates_and_are_clamped() {
        let Msg::Overlay { items, ttl, truncated, source } = ok(
            r#"{"type":"overlay","source":"det","boxes":[{"x0":320,"y0":240,"x1":0,"y1":480,"label":"a"},
                {"x0":-50,"y0":-10,"x1":9999,"y1":10,"color":"red"}],"points":[{"x":640,"y":0}]}"#,
        ) else {
            panic!("not an overlay")
        };
        assert_eq!((truncated, source.as_str(), ttl), (0, "det", DEFAULT_TTL));
        assert_eq!(items.len(), 3);
        // corners given in either order, converted to 0..1
        assert_eq!(items[0].shape, Shape::Box { x0: 0.0, y0: 0.5, x1: 0.5, y1: 1.0 });
        assert_eq!(items[0].label, "a");
        // out-of-range input is clamped, not rejected
        assert_eq!(items[1].shape, Shape::Box { x0: 0.0, y0: 0.0, x1: 1.0, y1: 10.0 / 480.0 });
        assert_eq!(items[1].color, [255, 80, 80]);
        assert_eq!(items[2].shape, Shape::Point { x: 1.0, y: 0.0 });
    }

    #[test]
    fn overlay_other_image_size_and_normalized_space() {
        let Msg::Overlay { items, .. } = ok(
            r#"{"type":"overlay","w":1280,"h":720,"points":[{"x":640,"y":360}]}"#,
        ) else {
            panic!()
        };
        assert_eq!(items[0].shape, Shape::Point { x: 0.5, y: 0.5 });
        let Msg::Overlay { items, .. } =
            ok(r#"{"type":"overlay","space":"norm","points":[{"x":0.25,"y":0.75}]}"#)
        else {
            panic!()
        };
        assert_eq!(items[0].shape, Shape::Point { x: 0.25, y: 0.75 });
        assert!(err(r#"{"type":"overlay","space":"cm"}"#).contains("space"));
        assert!(err(r#"{"type":"overlay","w":0,"h":10}"#).contains("positive"));
    }

    #[test]
    fn overlay_limits_and_bad_input() {
        let pts: Vec<String> = (0..40).map(|i| format!(r#"{{"x":{i},"y":1}}"#)).collect();
        let line = format!(r#"{{"type":"overlay","ttl":999,"points":[{}]}}"#, pts.join(","));
        let Msg::Overlay { items, truncated, ttl, .. } = ok(&line) else { panic!() };
        assert_eq!((items.len(), truncated), (MAX_ITEMS, 40 - MAX_ITEMS));
        assert_eq!(ttl, MAX_TTL);
        assert!(err(r#"{"type":"overlay","ttl":-1}"#).contains("ttl"));
        assert!(err(r#"{"type":"overlay","boxes":[{"x0":1,"y0":2,"x1":3}]}"#).contains("boxes[0]"));
        assert!(err(r#"{"type":"overlay","points":[{"x":"a","y":1}]}"#).contains("points[0]"));
        assert!(err("not json").contains("bad JSON"));
        assert!(err(r#"{"no":"type"}"#).contains("type"));
        assert!(err(r#"{"type":"fire"}"#).contains("unknown type"));
        // control characters are stripped from labels
        let Msg::Overlay { items, .. } =
            ok("{\"type\":\"overlay\",\"points\":[{\"x\":1,\"y\":1,\"label\":\"a\\u0007b\\nc\"}]}")
        else {
            panic!()
        };
        assert_eq!(items[0].label, "abc");
        let Msg::Overlay { items, .. } = ok(r#"{"type":"overlay","points":[{"x":1,"y":1,"label":"cup \u676f"}]}"#) else { panic!() };
        assert_eq!(items[0].label, "cup ?");
    }

    #[test]
    fn malformed_ttl_and_speed_are_refused_and_errors_stay_on_one_line() {
        assert_eq!(err(r#"{"type":"overlay","ttl":"1"}"#), "'ttl' must be a number");
        assert_eq!(err(r#"{"type":"overlay","ttl":null}"#), "'ttl' must be a number");
        assert_eq!(
            err(r#"{"type":"propose","speed":"fast","waypoints":[[1,2,3],[1,2,13]]}"#),
            "'speed' must be a number"
        );
        // absent still means the default
        let Msg::Overlay { ttl, .. } = ok(r#"{"type":"overlay","points":[]}"#) else { panic!() };
        assert_eq!(ttl, DEFAULT_TTL);
        let Msg::Propose(p) = ok(r#"{"type":"propose","waypoints":[[1,2,3],[1,2,13]]}"#) else {
            panic!()
        };
        assert_eq!(p.speed, 20.0);

        // a newline in the type must not reach the client reply or the HUD error line
        let e = err(r#"{"type":"x\nARMED"}"#);
        assert!(e.contains("unknown type") && !e.contains('\n'), "{e:?}");
        let link = AlgoLink::start(cfg(), "127.0.0.1:0");
        let r = link.handle_line(r#"{"type":"x\nARMED"}"#);
        assert!(!r["error"].as_str().unwrap().contains('\n'));
        assert!(!link.info().last_error.unwrap().contains('\n'));
    }

    #[test]
    fn proposals_are_validated() {
        let Msg::Propose(p) = ok(
            r#"{"type":"propose","id":"p1","label":"go","speed":500,"waypoints":[[1,2,3],[4,5,6]]}"#,
        ) else {
            panic!()
        };
        assert_eq!((p.id.as_str(), p.waypoints.len()), ("p1", 2));
        assert_eq!((p.speed, p.clamped), (30.0, true), "speed is capped at the configured maximum");
        let Msg::Propose(p) = ok(r#"{"type":"propose","waypoints":[[1,2,3],[1,2,13]]}"#) else { panic!() };
        assert_eq!((p.speed, p.clamped, p.id.as_str()), (20.0, false, "p"));
        assert!((p.length_mm - 10.0).abs() < 1e-3 && (p.duration - 0.5).abs() < 1e-3, "{} mm {} s", p.length_mm, p.duration);

        // a plan the operator could never run is refused to the sender, not left waiting
        assert!(err(r#"{"type":"propose","waypoints":[[1,2,3]]}"#).contains("no length"));
        assert!(err(r#"{"type":"propose","waypoints":[[0,0,0],[900,0,0]]}"#).contains("300"));
        assert!(err(r#"{"type":"propose"}"#).contains("waypoints"));
        assert!(err(r#"{"type":"propose","waypoints":[]}"#).contains("empty"));
        assert!(err(r#"{"type":"propose","waypoints":[[1,2]]}"#).contains("waypoints[0]"));
        assert!(err(r#"{"type":"propose","waypoints":[[1,2,"x"]]}"#).contains("waypoints[0][2]"));
        assert!(err(r#"{"type":"propose","waypoints":[[1,2,99999]]}"#).contains("5000"));
        assert!(err(r#"{"type":"propose","speed":0,"waypoints":[[1,2,3]]}"#).contains("speed"));
        assert!(err(r#"{"type":"propose","speed":-5,"waypoints":[[1,2,3]]}"#).contains("speed"));
        let many: Vec<String> = (0..=MAX_WAYPOINTS).map(|i| format!("[{i},0,0]")).collect();
        let line = format!(r#"{{"type":"propose","waypoints":[{}]}}"#, many.join(","));
        assert!(err(&line).contains("too many"));
    }

    fn prop(w: &[[f32; 3]], speed: f32) -> Proposal {
        Proposal {
            id: "t".into(),
            label: String::new(),
            source: String::new(),
            waypoints: w.to_vec(),
            speed,
            clamped: false,
            seq: 0,
            length_mm: 0.0,
            duration: 0.0,
        }
    }

    #[test]
    fn trajectory_starts_at_the_first_waypoint_and_moves_at_constant_speed() {
        let p = prop(&[[100.0, 0.0, 200.0], [130.0, 0.0, 200.0], [130.0, 40.0, 200.0]], 20.0);
        let t = build_trajectory(&p, 300.0).unwrap();
        assert!(t.robot, "a plan is in arm coordinates");
        assert_eq!(t.samples[0].p[..3], [100.0, 0.0, 200.0]);
        let last = t.samples.last().unwrap();
        assert_eq!(last.p[..3], [130.0, 40.0, 200.0]);
        // 30 + 40 = 70 mm at 20 mm/s
        assert!((last.t - 3.5).abs() < 1e-4, "{}", last.t);
        // no step between samples exceeds speed / rate (plus rounding), so nothing jumps
        let limit = 20.0 / REC_HZ + 1e-3;
        for w in t.samples.windows(2) {
            assert!(w[1].t > w[0].t);
            assert!(dist([w[0].p[0], w[0].p[1], w[0].p[2]], [w[1].p[0], w[1].p[1], w[1].p[2]]) <= limit);
        }
    }

    #[test]
    fn repeated_points_do_not_stall_the_clock() {
        let p = prop(&[[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 30.0]], 30.0);
        let t = build_trajectory(&p, 300.0).unwrap();
        assert!((t.duration() - 1.0).abs() < 1e-4);
    }

    #[test]
    fn trajectory_refusals() {
        let far = prop(&[[0.0, 0.0, 0.0], [400.0, 0.0, 0.0]], 20.0);
        assert!(build_trajectory(&far, 300.0).unwrap_err().contains("300"));
        let single = prop(&[[1000.0, 0.0, 0.0]], 20.0);
        assert!(build_trajectory(&single, 300.0).unwrap_err().contains("no length"));
        let still = prop(&[[5.0, 5.0, 5.0], [5.0, 5.0, 5.0]], 20.0);
        assert!(build_trajectory(&still, 300.0).unwrap_err().contains("no length"));
        // a long zig-zag stays within 300 mm of its start, so only the length limit applies:
        // nine legs of 250 mm = 2250 mm is refused, eight legs is exactly 2000 and allowed
        let zig = |legs: usize| -> Vec<[f32; 3]> {
            (0..=legs).map(|i| [if i % 2 == 1 { 250.0 } else { 0.0 }, 0.0, 0.0]).collect()
        };
        assert!(build_trajectory(&prop(&zig(9), 30.0), 300.0).unwrap_err().contains("long"));
        assert!(build_trajectory(&prop(&zig(8), 30.0), 300.0).is_ok(), "exactly at the limit is allowed");
    }
    #[test]
    fn the_link_keeps_overlays_briefly_and_proposals_until_taken() {
        let link = AlgoLink::start(cfg(), "127.0.0.1:0");
        let r = link.handle_line(r#"{"type":"overlay","ttl":0.2,"points":[{"x":1,"y":1}]}"#);
        assert_eq!(r["ok"], true);
        assert_eq!(link.overlay().unwrap().items.len(), 1);
        thread::sleep(Duration::from_millis(350));
        assert!(link.overlay().is_none(), "a stale overlay must disappear");

        let r = link.handle_line(r#"{"type":"propose","id":"a","waypoints":[[0,0,0],[0,0,10]]}"#);
        assert_eq!((r["pending"].clone(), r["needs_operator_accept"].clone()), (json!(true), json!(true)));
        assert_eq!(r["replaced"], false);
        let r = link.handle_line(r#"{"type":"propose","id":"b","waypoints":[[0,0,0],[0,0,20]]}"#);
        assert_eq!(r["replaced"], true);
        assert_eq!(link.proposal().unwrap().0.id, "b");
        assert_eq!(link.handle_line(r#"{"type":"cancel","id":"zzz"}"#)["cancelled"], false);
        assert!(link.proposal().is_some(), "cancelling another id must not drop the proposal");
        assert_eq!(link.handle_line(r#"{"type":"cancel","id":"b"}"#)["cancelled"], true);
        assert!(link.proposal().is_none());
        link.handle_line(r#"{"type":"propose","waypoints":[[0,0,0],[0,0,10]]}"#);
        let seq = link.proposal().unwrap().0.seq;
        assert!(link.take_proposal_seq(seq).is_ok());
        assert!(matches!(link.take_proposal_seq(seq), Err(TakeError::None)));

        let r = link.handle_line("garbage");
        assert_eq!(r["ok"], false);
        let i = link.info();
        assert_eq!((i.rejected, i.messages > 0), (1, true));
        assert!(i.last_error.unwrap().contains("bad JSON"));
    }

    #[test]
    fn text_labels_are_parsed_and_need_text() {
        let Msg::Overlay { items, .. } =
            ok(r#"{"type":"overlay","texts":[{"x":64,"y":48,"text":"2 objects","color":"cyan"}]}"#)
        else {
            panic!()
        };
        assert_eq!(items[0].shape, Shape::Text { x: 0.1, y: 0.1 });
        assert_eq!((items[0].label.as_str(), items[0].color), ("2 objects", [80, 220, 255]));
        assert!(err(r#"{"type":"overlay","texts":[{"x":1,"y":1}]}"#).contains("texts[0]"));
        assert!(err(r#"{"type":"overlay","texts":[{"x":1,"text":"a"}]}"#).contains("texts[0]"));
    }

    #[test]
    fn port_setting_is_loopback_only_and_forgiving() {
        assert_eq!(bind_addr(None).as_deref(), Some("127.0.0.1:7790"));
        assert_eq!(bind_addr(Some("")).as_deref(), Some("127.0.0.1:7790"));
        assert_eq!(bind_addr(Some(" 7800 ")).as_deref(), Some("127.0.0.1:7800"));
        assert_eq!(bind_addr(Some("abc")).as_deref(), Some("127.0.0.1:7790"));
        assert_eq!(bind_addr(Some("80")).as_deref(), Some("127.0.0.1:7790"), "privileged ports are ignored");
        assert_eq!(bind_addr(Some("OFF")), None);
        assert_eq!(bind_addr(Some("no")), None);
    }

    #[test]
    fn a_proposal_that_nobody_accepts_expires() {
        let mut c = cfg();
        c.proposal_ttl = 0.2;
        let link = AlgoLink::start(c, "127.0.0.1:0");
        link.handle_line(r#"{"type":"propose","id":"a","waypoints":[[0,0,0],[0,0,10]]}"#);
        let (p, left) = link.proposal().unwrap();
        assert_eq!(p.id, "a");
        assert!(left > 0.0 && left <= 0.2);
        let seq = p.seq;
        thread::sleep(Duration::from_millis(350));
        assert_eq!(
            link.take_proposal_seq(seq),
            Err(TakeError::Expired),
            "an expired plan cannot be accepted"
        );
        assert!(link.proposal().is_none());
        let st = link.handle_line(r#"{"type":"state"}"#);
        assert_eq!(st["proposal_pending"], false);
        assert!(st["last_plan"].as_str().unwrap().contains("expired"));
    }

    #[test]
    fn declining_and_cancelling_are_reported_in_state() {
        let link = AlgoLink::start(cfg(), "127.0.0.1:0");
        link.handle_line(r#"{"type":"propose","id":"a","waypoints":[[0,0,0],[0,0,10]]}"#);
        assert!(link.reject_proposal());
        assert!(!link.reject_proposal(), "nothing left to reject");
        assert!(link.handle_line(r#"{"type":"state"}"#)["last_plan"].as_str().unwrap().contains("rejected"));
        link.handle_line(r#"{"type":"propose","id":"b","waypoints":[[0,0,0],[0,0,10]]}"#);
        link.handle_line(r#"{"type":"cancel"}"#);
        assert!(link.handle_line(r#"{"type":"state"}"#)["last_plan"].as_str().unwrap().contains("cancelled"));
        link.set_outcome("finished");
        assert_eq!(link.handle_line(r#"{"type":"state"}"#)["last_plan"], "finished");
    }

    #[test]
    fn each_overlay_gets_a_new_sequence_number() {
        let link = AlgoLink::start(cfg(), "127.0.0.1:0");
        link.handle_line(r#"{"type":"overlay","points":[{"x":1,"y":1}]}"#);
        let a = link.overlay().unwrap().seq;
        link.handle_line(r#"{"type":"overlay","points":[{"x":1,"y":1}]}"#);
        assert_ne!(a, link.overlay().unwrap().seq);
    }

    #[test]
    fn a_replaced_proposal_is_a_new_plan() {
        let link = AlgoLink::start(cfg(), "127.0.0.1:0");
        link.handle_line(r#"{"type":"propose","id":"a","waypoints":[[0,0,0],[0,0,10]]}"#);
        let first = link.proposal().unwrap().0.seq;
        link.handle_line(r#"{"type":"propose","id":"a","waypoints":[[0,0,0],[0,0,50]]}"#);
        let second = link.proposal().unwrap().0.seq;
        assert!(second > first, "same id, new content must not look unchanged");
    }

    #[test]
    fn accept_only_takes_the_plan_the_operator_saw() {
        let link = AlgoLink::start(cfg(), "127.0.0.1:0");
        assert_eq!(link.take_proposal_seq(0), Err(TakeError::None), "nothing waiting");

        link.handle_line(r#"{"type":"propose","id":"a","waypoints":[[0,0,0],[0,0,10]]}"#);
        let first = link.proposal().unwrap().0.seq;
        // The client replaces the plan after the card showed `first`.
        link.handle_line(r#"{"type":"propose","id":"a","waypoints":[[0,0,0],[0,0,50]]}"#);
        assert_eq!(link.take_proposal_seq(first), Err(TakeError::Changed));
        let second = link.proposal().expect("the new plan stays pending").0.seq;
        assert!(second > first);
        let p = link.take_proposal_seq(second).expect("the plan on screen is taken");
        assert_eq!(p.id, "a");
        assert!(matches!(link.take_proposal_seq(second), Err(TakeError::None)), "taken exactly once");
    }

    fn talk(port: u16) -> (BufReader<TcpStream>, TcpStream) {
        let s = TcpStream::connect(("127.0.0.1", port)).unwrap();
        s.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        (BufReader::new(s.try_clone().unwrap()), s)
    }

    fn read_json(r: &mut BufReader<TcpStream>) -> Value {
        let mut l = String::new();
        r.read_line(&mut l).unwrap();
        serde_json::from_str(&l).unwrap_or_else(|e| panic!("{e}: {l:?}"))
    }

    #[test]
    fn tcp_round_trip() {
        let link = AlgoLink::start(cfg(), "127.0.0.1:0");
        let port = link.port();
        assert_ne!(port, 0);
        let (mut r, mut w) = talk(port);
        let hello = read_json(&mut r);
        assert_eq!(hello["type"], "hello");
        assert_eq!(hello["protocol"], PROTOCOL);
        assert_eq!(hello["plan_mode"], "ghost");
        assert_eq!(hello["max_speed_mm_s"], 30.0);

        writeln!(w, r#"{{"type":"ping"}}"#).unwrap();
        assert_eq!(read_json(&mut r)["type"], "pong");
        writeln!(w, r#"{{"type":"overlay","source":"t","boxes":[{{"x0":1,"y0":1,"x1":9,"y1":9}}]}}"#).unwrap();
        let ack = read_json(&mut r);
        assert_eq!((ack["ok"].clone(), ack["items"].clone()), (json!(true), json!(1)));
        assert_eq!(link.overlay().unwrap().source, "t");

        link.set_state(json!({ "type": "state", "armed": false, "pose": null }));
        writeln!(w, r#"{{"type":"state"}}"#).unwrap();
        let st = read_json(&mut r);
        assert_eq!((st["ok"].clone(), st["armed"].clone()), (json!(true), json!(false)));

        // a bad line is answered and the connection stays usable
        writeln!(w, "{{").unwrap();
        assert_eq!(read_json(&mut r)["ok"], false);
        writeln!(w).unwrap(); // blank lines are ignored
        writeln!(w, r#"{{"type":"ping"}}"#).unwrap();
        assert_eq!(read_json(&mut r)["type"], "pong");
        assert_eq!(link.info().clients, 1);
    }

    #[test]
    fn an_oversized_line_is_refused_and_the_connection_closed() {
        let link = AlgoLink::start(cfg(), "127.0.0.1:0");
        let (mut r, mut w) = talk(link.port());
        read_json(&mut r);
        let big = vec![b'x'; MAX_LINE + 10];
        let _ = w.write_all(&big);
        let reply = read_json(&mut r);
        assert_eq!(reply["ok"], false);
        assert!(reply["error"].as_str().unwrap().contains("too long"));
        let mut rest = String::new();
        assert_eq!(r.read_line(&mut rest).unwrap_or(0), 0, "the server must close the connection");
    }

    #[test]
    fn a_web_page_cannot_use_the_port() {
        let link = AlgoLink::start(cfg(), "127.0.0.1:0");
        let (mut r, mut w) = talk(link.port());
        read_json(&mut r);
        // what a browser fetch() to http://127.0.0.1:port/ sends, body included
        let req = "POST / HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: 17\r\n\r\n{\"type\":\"clear\"}\n";
        w.write_all(req.as_bytes()).unwrap();
        let reply = read_json(&mut r);
        assert_eq!(reply["ok"], false);
        assert!(reply["error"].as_str().unwrap().contains("not HTTP"));
        let mut rest = String::new();
        assert_eq!(r.read_line(&mut rest).unwrap_or(0), 0, "the connection is closed");
        assert_eq!(link.info().messages, 0, "nothing in the request was acted on");
    }

    #[test]
    fn half_a_line_is_never_acted_on() {
        let link = AlgoLink::start(cfg(), "127.0.0.1:0");
        let (mut r, mut w) = talk(link.port());
        read_json(&mut r);
        w.write_all(br#"{"type":"overlay","points":[{"x":1,"y":1}]}"#).unwrap();
        w.shutdown(std::net::Shutdown::Write).unwrap();
        let mut rest = String::new();
        assert_eq!(r.read_line(&mut rest).unwrap_or(0), 0, "closed without a reply");
        assert!(link.overlay().is_none());
        assert_eq!(link.info().messages, 0);
    }

    #[test]
    fn plans_are_refused_unless_enabled() {
        let mut c = cfg();
        c.plan = PlanMode::Off;
        let link = AlgoLink::start(c, "127.0.0.1:0");
        let r = link.handle_line(r#"{"type":"propose","waypoints":[[0,0,0],[0,0,10]]}"#);
        assert_eq!(r["ok"], false);
        assert!(r["error"].as_str().unwrap().contains("NERO_ALGO_PLAN"));
        assert!(link.proposal().is_none());
        // overlays still work with plans off
        assert_eq!(link.handle_line(r#"{"type":"overlay","points":[{"x":1,"y":1}]}"#)["ok"], true);
        assert_eq!(PlanMode::parse(""), PlanMode::Off);
        assert_eq!(PlanMode::parse("1"), PlanMode::Off, "only the named modes enable plans");
        assert_eq!(PlanMode::parse("true"), PlanMode::Off);
        assert_eq!(PlanMode::parse(" Ghost "), PlanMode::Ghost);
        assert_eq!(PlanMode::parse("DRIVE"), PlanMode::Drive);
        assert!(PlanMode::Drive.drive() && !PlanMode::Ghost.drive() && !PlanMode::Off.drive());
    }

    #[test]
    fn only_a_few_clients_are_served_at_once() {
        let link = AlgoLink::start(cfg(), "127.0.0.1:0");
        let mut keep = Vec::new();
        for _ in 0..MAX_CLIENTS {
            let (mut r, w) = talk(link.port());
            assert_eq!(read_json(&mut r)["type"], "hello");
            keep.push((r, w));
        }
        let (mut r, _w) = talk(link.port());
        let v = read_json(&mut r);
        assert_eq!(v["ok"], false);
        assert!(v["error"].as_str().unwrap().contains("too many"));
        drop(keep);
    }

    #[test]
    fn a_busy_port_is_reported_not_fatal() {
        let first = AlgoLink::start(cfg(), "127.0.0.1:0");
        let second = AlgoLink::start(cfg(), &format!("127.0.0.1:{}", first.port()));
        assert!(second.info().bind_error.unwrap().contains("cannot listen"));
        assert_eq!(second.port(), 0);
        let off = AlgoLink::disabled(cfg());
        assert!(off.info().bind_error.unwrap().contains("disabled"));
    }
}
