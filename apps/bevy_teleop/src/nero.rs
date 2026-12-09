//! Arm link over the robot_agent broker (JSON lines on TCP).
//!
//! The broker (`python -m robot_agent.broker.armd`, or the gamepad teleop in
//! `--execute` mode) is the single owner of the CAN bus. This app is one more
//! client: it reads the broadcast `state` lines (7 joint angles), computes the
//! `link7` pose with forward kinematics, and turns Cartesian jog / playback
//! targets into `joint_target` commands with a short TTL.
//!
//! Wire protocol (see docs/broker-protocol.md):
//!   -> {"type":"joint_target","client_id":"bevy","client_kind":"web","seq":N,
//!       "ttl_s":0.5,"joints_deg":[..7],"speed_percent":5}
//!   -> {"type":"heartbeat"|"stop", ...}
//!   <- {"type":"ack","seq":N,"accepted":true,"error":null}
//!   <- {"type":"state","q_deg":[..7],"armed":true,"enabled":true,...}
//!
//! The app never enables the arm. `F1` only allows this client to send
//! targets once the broker reports an armed, enabled owner; `F2`/Capture stops
//! sending and asks the owner to `stop` (hold position).

use std::io::{BufRead, BufReader, ErrorKind, Write};
use std::net::{SocketAddr, TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use serde_json::{Value, json};

use crate::kin;

const POSE_TTL: Duration = Duration::from_millis(500);
const COMMAND_TTL_S: f64 = 0.5;
const HEARTBEAT_EVERY: Duration = Duration::from_secs(2);
const CLIENT_ID: &str = "bevy";
const CLIENT_KIND: &str = "web";

#[derive(Clone, Debug)]
pub struct Config {
    /// Broker address, `host:port` (RA_BROKER_HOST / RA_BROKER_PORT).
    pub broker: String,
    /// `speed_percent` sent with every joint target.
    pub speed: u32,
    pub step_mm: f32,
    pub tick: Duration,
    /// Playback is cut if the commanded target is farther than this from the measured pose.
    pub play_max_mm: f32,
    /// Camera views only: no arm link at all (no connection, no motion).
    pub video_only: bool,
}

fn flag(key: &str) -> bool {
    matches!(
        std::env::var(key).unwrap_or_default().to_ascii_lowercase().as_str(),
        "1" | "true" | "on" | "yes"
    )
}

impl Config {
    pub fn from_env() -> Self {
        let host = env_or("RA_BROKER_HOST", "127.0.0.1");
        let port: u16 = parse_env("RA_BROKER_PORT", 7789u16);
        Self {
            broker: format!("{host}:{port}"),
            speed: parse_env("NERO_SPEED", 5u32).clamp(1, 100),
            step_mm: parse_env("NERO_JOG_MM", 1.0f32).clamp(0.2, 10.0),
            tick: Duration::from_millis(parse_env("NERO_TICK_MS", 100u64).clamp(50, 500)),
            play_max_mm: play_limit(std::env::var("NERO_PLAY_MAX_MM").ok().as_deref()),
            video_only: flag("NERO_VIDEO_ONLY"),
        }
    }
}

pub type NeroConfig = Config;

fn env_or(key: &str, default: &str) -> String {
    std::env::var(key)
        .ok()
        .filter(|value| !value.trim().is_empty())
        .unwrap_or_else(|| default.to_string())
}

fn parse_env<T: std::str::FromStr + Copy>(key: &str, default: T) -> T {
    std::env::var(key)
        .ok()
        .and_then(|value| value.trim().parse().ok())
        .unwrap_or(default)
}

/// Playback cut (mm). The README and the safety model promise 25 mm, so a configured
/// value can only make it stricter: bad input falls back to 25 and the range is 5..=25.
fn play_limit(raw: Option<&str>) -> f32 {
    raw.and_then(|value| value.parse::<f32>().ok())
        .filter(|value| value.is_finite())
        .unwrap_or(25.0)
        .clamp(5.0, 25.0)
}

/// `link7` pose: millimetres and fixed-axis XYZ radians.
#[derive(Clone, Copy, Debug)]
pub struct Pose {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub rx: f32,
    pub ry: f32,
    pub rz: f32,
    pub stamp: Option<Instant>,
}

impl Default for Pose {
    fn default() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            rx: 0.0,
            ry: 0.0,
            rz: 0.0,
            stamp: None,
        }
    }
}

impl Pose {
    fn from_joints(q_rad: &[f64; 7]) -> Self {
        let (p, rpy) = kin::pose(q_rad);
        Self {
            x: p[0] as f32,
            y: p[1] as f32,
            z: p[2] as f32,
            rx: rpy[0] as f32,
            ry: rpy[1] as f32,
            rz: rpy[2] as f32,
            stamp: Some(Instant::now()),
        }
    }

    pub fn is_fresh(self) -> bool {
        self.stamp
            .map(|stamp| stamp.elapsed() <= POSE_TTL)
            .unwrap_or(false)
    }

    /// Absolute position target; orientation stays at the measured value.
    fn at(self, xyz: [f32; 3]) -> Self {
        Self {
            x: xyz[0],
            y: xyz[1],
            z: xyz[2],
            stamp: None,
            ..self
        }
    }

    fn offset(self, dx: f32, dy: f32, dz: f32, step_mm: f32) -> Self {
        Self {
            x: self.x + dx * step_mm,
            y: self.y + dy * step_mm,
            z: self.z + dz * step_mm,
            rx: self.rx,
            ry: self.ry,
            rz: self.rz,
            stamp: None,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Status {
    /// TCP session to the broker is up and state lines arrive.
    pub connected: bool,
    /// The broker reports an armed owner with all joints enabled.
    pub owner_ready: bool,
    /// This client is allowed to send targets (F1 pressed and owner ready).
    pub armed: bool,
    pub pose: Option<Pose>,
    pub target: Option<Pose>,
    pub error: Option<String>,
    pub play_fault: Option<String>,
}

struct Shared {
    status: Mutex<Status>,
    /// Latest measured joints (radians) with the time they arrived.
    joints: Mutex<Option<([f64; 7], Instant)>>,
    jog: Mutex<(f32, f32, f32)>,
    /// Absolute xyz (mm) from trajectory playback. Takes priority over jog.
    playback: Mutex<Option<[f32; 3]>>,
    desired_arm: AtomicBool,
    /// Set by `disarm()`: the link thread sends one `stop` to the owner.
    stop_requested: AtomicBool,
    stop: AtomicBool,
}

impl Shared {
    fn new() -> Self {
        Self {
            status: Mutex::new(Status::default()),
            joints: Mutex::new(None),
            jog: Mutex::new((0.0, 0.0, 0.0)),
            playback: Mutex::new(None),
            desired_arm: AtomicBool::new(false),
            stop_requested: AtomicBool::new(false),
            stop: AtomicBool::new(false),
        }
    }

    fn set_error(&self, error: impl Into<String>) {
        self.status.lock().unwrap().error = Some(error.into());
    }

    fn fresh_joints(&self) -> Option<[f64; 7]> {
        self.joints
            .lock()
            .unwrap()
            .filter(|(_, at)| at.elapsed() <= POSE_TTL)
            .map(|(q, _)| q)
    }
}

#[derive(Clone, bevy::prelude::Resource)]
pub struct NeroLink {
    shared: Arc<Shared>,
    config: Arc<Config>,
}

impl NeroLink {
    pub fn start(config: Config) -> Self {
        let shared = Arc::new(Shared::new());
        let config = Arc::new(config);

        if config.video_only {
            // No thread: nothing can connect to the broker or move the arm.
            shared.set_error("video-only mode: arm link disabled");
            return Self { shared, config };
        }

        let link_shared = shared.clone();
        let link_config = config.clone();
        thread::Builder::new()
            .name("arm-broker".to_string())
            .spawn(move || link_loop(link_shared, link_config))
            .expect("failed to spawn arm broker thread");

        Self { shared, config }
    }

    pub fn config(&self) -> &Config {
        &self.config
    }

    pub fn set_jog(&self, forward: f32, left: f32, up: f32) {
        *self.shared.jog.lock().unwrap() = (forward, left, up);
    }

    pub fn arm(&self) {
        if self.config.video_only {
            self.shared.set_error("video-only mode: arm link disabled");
            return;
        }
        let jog = *self.shared.jog.lock().unwrap();
        let mut status = self.shared.status.lock().unwrap();
        if !status.connected || !status.pose.map(|pose| pose.is_fresh()).unwrap_or(false) {
            status.error = Some("arm refused: no fresh joint state from the broker".to_string());
            return;
        }
        if !status.owner_ready {
            status.error = Some("arm refused: broker owner is not armed/enabled".to_string());
            return;
        }
        if jog.0.abs() + jog.1.abs() + jog.2.abs() > 0.01 {
            status.error = Some("arm refused: release WASD first".to_string());
            return;
        }
        drop(status);
        self.shared.desired_arm.store(true, Ordering::Relaxed);
    }

    pub fn disarm(&self) {
        let was_armed = self.shared.desired_arm.swap(false, Ordering::Relaxed);
        *self.shared.playback.lock().unwrap() = None;
        self.shared.status.lock().unwrap().armed = false;
        if was_armed {
            self.shared.stop_requested.store(true, Ordering::Relaxed);
        }
    }

    /// Absolute xyz target (mm) for trajectory playback; `None` stops sending.
    /// Ignored unless the arm is armed. Keyboard/pad jog is suppressed while set.
    pub fn set_playback(&self, xyz: Option<[f32; 3]>) {
        *self.shared.playback.lock().unwrap() = xyz;
    }

    /// Why playback was cut by the link thread, if it was. Read once.
    pub fn take_play_fault(&self) -> Option<String> {
        self.shared.status.lock().unwrap().play_fault.take()
    }

    pub fn status(&self) -> Status {
        self.shared.status.lock().unwrap().clone()
    }
}

impl Drop for NeroLink {
    fn drop(&mut self) {
        // Resources are cloned; only the last handle stops the thread.
        if Arc::strong_count(&self.shared) <= 2 {
            self.shared.stop.store(true, Ordering::Relaxed);
        }
    }
}

fn resolve(addr: &str) -> Result<SocketAddr, String> {
    addr.to_socket_addrs()
        .map_err(|error| format!("broker address {addr}: {error}"))?
        .next()
        .ok_or_else(|| format!("broker address {addr}: no address"))
}

fn mark_down(shared: &Shared, error: String) {
    shared.desired_arm.store(false, Ordering::Relaxed);
    *shared.joints.lock().unwrap() = None;
    let mut status = shared.status.lock().unwrap();
    status.connected = false;
    status.owner_ready = false;
    status.armed = false;
    status.error = Some(error);
}

fn link_loop(shared: Arc<Shared>, config: Arc<Config>) {
    while !shared.stop.load(Ordering::Relaxed) {
        let result = resolve(&config.broker).and_then(|addr| {
            TcpStream::connect_timeout(&addr, Duration::from_secs(1))
                .map_err(|error| format!("broker {}: {error}", config.broker))
        });
        match result {
            Ok(stream) => {
                eprintln!("[arm] broker connected: {}", config.broker);
                let error = match session(&shared, &config, stream) {
                    Ok(()) => "broker session closed".to_string(),
                    Err(error) => error,
                };
                mark_down(&shared, error);
            }
            Err(error) => {
                mark_down(&shared, error);
                thread::sleep(Duration::from_millis(1200));
            }
        }
    }
}

struct Writer {
    stream: TcpStream,
    seq: u64,
}

impl Writer {
    fn send(&mut self, kind: &str, ttl_s: f64, fields: Value) -> Result<u64, String> {
        self.seq += 1;
        let mut message = json!({
            "type": kind,
            "client_id": CLIENT_ID,
            "client_kind": CLIENT_KIND,
            "seq": self.seq,
            "ttl_s": ttl_s,
        });
        if let (Some(object), Value::Object(extra)) = (message.as_object_mut(), fields) {
            object.extend(extra);
        }
        let mut line = message.to_string();
        line.push('\n');
        self.stream
            .write_all(line.as_bytes())
            .map_err(|error| format!("broker write: {error}"))?;
        Ok(self.seq)
    }
}

fn session(shared: &Shared, config: &Config, stream: TcpStream) -> Result<(), String> {
    stream
        .set_read_timeout(Some(Duration::from_millis(20)))
        .map_err(|error| format!("broker socket: {error}"))?;
    let _ = stream.set_nodelay(true);
    let mut writer = Writer {
        stream: stream
            .try_clone()
            .map_err(|error| format!("broker socket: {error}"))?,
        seq: 0,
    };
    let mut reader = BufReader::new(stream);
    let mut buffer: Vec<u8> = Vec::new();
    let mut last_heartbeat = Instant::now() - HEARTBEAT_EVERY;
    let mut last_tick = Instant::now() - config.tick;
    let mut motion_seq: Option<u64> = None;

    writer.send("heartbeat", 1.0, json!({}))?;
    shared.status.lock().unwrap().connected = true;

    while !shared.stop.load(Ordering::Relaxed) {
        // Drain whatever lines arrived; a timeout keeps the partial line.
        loop {
            match reader.read_until(b'\n', &mut buffer) {
                Ok(0) => return Err("broker closed the connection".to_string()),
                Ok(_) => {
                    if buffer.last() == Some(&b'\n') {
                        if let Ok(value) = serde_json::from_slice::<Value>(&buffer) {
                            handle_line(shared, &value, motion_seq);
                        }
                        buffer.clear();
                    }
                }
                Err(error)
                    if matches!(error.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) =>
                {
                    break;
                }
                Err(error) => return Err(format!("broker read: {error}")),
            }
        }

        if shared.stop_requested.swap(false, Ordering::Relaxed) {
            writer.send("stop", 1.0, json!({}))?;
        }
        if last_heartbeat.elapsed() >= HEARTBEAT_EVERY {
            last_heartbeat = Instant::now();
            writer.send("heartbeat", 1.0, json!({}))?;
        }
        if last_tick.elapsed() >= config.tick {
            last_tick = Instant::now();
            if let Some(seq) = control_step(shared, config, &mut writer)? {
                motion_seq = Some(seq);
            }
        }
    }
    Ok(())
}

fn handle_line(shared: &Shared, value: &Value, motion_seq: Option<u64>) {
    match value.get("type").and_then(Value::as_str) {
        Some("state") => {
            let q = value.get("q_deg").and_then(Value::as_array).and_then(|items| {
                if items.len() < 7 {
                    return None;
                }
                let mut q = [0.0f64; 7];
                for (slot, item) in q.iter_mut().zip(items.iter()) {
                    *slot = item.as_f64().filter(|v| v.is_finite())?.to_radians();
                }
                Some(q)
            });
            let owner_ready = value.get("running").and_then(Value::as_bool).unwrap_or(true)
                && value.get("armed").and_then(Value::as_bool).unwrap_or(false)
                && value.get("enabled").and_then(Value::as_bool).unwrap_or(false);
            if let Some(q) = q {
                *shared.joints.lock().unwrap() = Some((q, Instant::now()));
            }
            let mut status = shared.status.lock().unwrap();
            status.connected = true;
            status.owner_ready = owner_ready;
            if let Some(q) = q {
                status.pose = Some(Pose::from_joints(&q));
            }
            if !owner_ready {
                status.armed = false;
            }
        }
        Some("ack") => {
            let accepted = value.get("accepted").and_then(Value::as_bool).unwrap_or(false);
            if accepted {
                return;
            }
            let reason = value
                .get("error")
                .and_then(Value::as_str)
                .unwrap_or("rejected")
                .to_string();
            let is_motion = motion_seq.is_some() && value.get("seq").and_then(Value::as_u64) == motion_seq;
            if is_motion && shared.playback.lock().unwrap().take().is_some() {
                shared.status.lock().unwrap().play_fault = Some(format!("broker: {reason}"));
            }
            shared.set_error(format!("broker rejected command: {reason}"));
        }
        _ => {}
    }
}

/// One control tick. Returns the seq of a joint target if one was sent.
fn control_step(shared: &Shared, config: &Config, writer: &mut Writer) -> Result<Option<u64>, String> {
    let desired_arm = shared.desired_arm.load(Ordering::Relaxed);
    let (armed, pose) = {
        let mut status = shared.status.lock().unwrap();
        status.armed = desired_arm && status.connected && status.owner_ready;
        (status.armed, status.pose)
    };
    let joints = shared.fresh_joints();
    let pose = pose.filter(|pose| pose.is_fresh());

    let playback = *shared.playback.lock().unwrap();
    if let Some(goal) = playback {
        let mut fault: Option<String> = None;
        let mut sent = None;
        match (armed, pose, joints) {
            (true, Some(pose), Some(q)) => {
                let d = ((goal[0] - pose.x).powi(2)
                    + (goal[1] - pose.y).powi(2)
                    + (goal[2] - pose.z).powi(2))
                .sqrt();
                // Fail closed: a NaN distance is treated as too far.
                if !(d <= config.play_max_mm) {
                    fault = Some(format!(
                        "target is {d:.0} mm from the arm (limit {:.0})",
                        config.play_max_mm
                    ));
                } else {
                    let target = pose.at(goal);
                    match send_pose(writer, config, &q, target) {
                        Ok(seq) => {
                            shared.status.lock().unwrap().target = Some(target);
                            sent = Some(seq);
                        }
                        Err(error) => fault = Some(error),
                    }
                }
            }
            (false, _, _) => fault = Some("arm is not armed".to_string()),
            (true, _, _) => fault = Some("no fresh joint state".to_string()),
        }
        if let Some(reason) = fault {
            *shared.playback.lock().unwrap() = None;
            let mut status = shared.status.lock().unwrap();
            status.play_fault = Some(reason.clone());
            status.error = Some(format!("playback stopped: {reason}"));
        }
        return Ok(sent);
    }

    if !armed {
        return Ok(None);
    }
    let jog = *shared.jog.lock().unwrap();
    if jog.0.abs() + jog.1.abs() + jog.2.abs() <= 0.01 {
        return Ok(None);
    }
    match (pose, joints) {
        (Some(pose), Some(q)) => {
            let target = pose.offset(jog.0, jog.1, jog.2, config.step_mm);
            match send_pose(writer, config, &q, target) {
                Ok(seq) => {
                    let mut status = shared.status.lock().unwrap();
                    status.target = Some(target);
                    status.error = None;
                    Ok(Some(seq))
                }
                Err(error) if error.starts_with("broker write") => Err(error),
                Err(error) => {
                    // IK refused the step (limits, singularity, jump): stop
                    // jogging so the operator re-arms deliberately.
                    shared.desired_arm.store(false, Ordering::Relaxed);
                    let mut status = shared.status.lock().unwrap();
                    status.armed = false;
                    status.error = Some(error);
                    Ok(None)
                }
            }
        }
        _ => {
            shared.set_error("waiting for fresh joint state");
            Ok(None)
        }
    }
}

/// Solve IK from the measured joints and send one `joint_target`.
fn send_pose(writer: &mut Writer, config: &Config, q: &[f64; 7], target: Pose) -> Result<u64, String> {
    let xyz = [target.x as f64, target.y as f64, target.z as f64];
    let rpy = [target.rx as f64, target.ry as f64, target.rz as f64];
    let solution = kin::ik(q, xyz, rpy)?;
    let joints_deg: Vec<f64> = solution.iter().map(|v| v.to_degrees()).collect();
    writer.send(
        "joint_target",
        COMMAND_TTL_S,
        json!({ "joints_deg": joints_deg, "speed_percent": config.speed }),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn playback_cut_falls_back_and_cannot_be_widened() {
        assert_eq!(play_limit(None), 25.0);
        assert_eq!(play_limit(Some("NaN")), 25.0);
        assert_eq!(play_limit(Some("inf")), 25.0);
        assert_eq!(play_limit(Some("nonsense")), 25.0);
        assert_eq!(play_limit(Some("100")), 25.0, "the 25 mm promise cannot be widened");
        assert_eq!(play_limit(Some("0")), 5.0);
        assert_eq!(play_limit(Some("10")), 10.0);
    }

    #[test]
    fn state_line_updates_pose_and_owner_flags() {
        let shared = Shared::new();
        let line = json!({"type": "state", "q_deg": [0, 0, 0, 0, 0, 0, 0],
                          "armed": true, "enabled": true, "running": true});
        handle_line(&shared, &line, None);
        let status = shared.status.lock().unwrap().clone();
        assert!(status.connected && status.owner_ready);
        let pose = status.pose.expect("pose");
        assert!((pose.z - 718.01).abs() < 0.01, "{pose:?}");
        assert!(shared.fresh_joints().is_some());
    }

    #[test]
    fn rejected_motion_cuts_playback() {
        let shared = Shared::new();
        *shared.playback.lock().unwrap() = Some([0.0, 0.0, 0.0]);
        let ack = json!({"type": "ack", "seq": 7, "accepted": false, "error": "superseded"});
        handle_line(&shared, &ack, Some(7));
        assert!(shared.playback.lock().unwrap().is_none());
        assert!(shared.status.lock().unwrap().play_fault.is_some());
    }
}
