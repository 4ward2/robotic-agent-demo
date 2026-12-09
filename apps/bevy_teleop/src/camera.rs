//! TCP client for `tools/orbbec/capture_service.py` (NRC1 protocol).
//!
//! The camera service publishes a JSON metadata line followed by binary frames:
//!
//! ```text
//! FrameHeader  <4sHHQQI   magic=b"NRC1", version, count, seq, ts_ns, payload_bytes
//! Descriptor   <BBHHHI    stream_id, format, flags, width, height, size   (x count)
//! Payloads     raw bytes in descriptor order
//! ```
//!
//! Stream ids: 1 = DEPTH (u16 mm), 2 = IR (u16), 3 = COLOR (RGB24 or JPEG).
//! The reader thread only splits frames off the wire; a decoder thread converts
//! them, so a slow JPEG never backs up the socket. Only the newest decoded frame
//! is kept, so the render loop never backs up either.

use std::io::{BufRead, BufReader, Read};
use std::net::{Shutdown, TcpStream};
use std::sync::atomic::{AtomicBool, Ordering};
#[cfg(test)]
use std::sync::atomic::AtomicU64;
use std::sync::{Arc, Condvar, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use serde_json::Value;

pub const DEFAULT_ADDR: &str = "127.0.0.1:7777";

const FRAME_MAGIC: &[u8; 4] = b"NRC1";
const HEADER_SIZE: usize = 28;
const DESC_SIZE: usize = 12;
const MAX_PAYLOAD: usize = 64 * 1024 * 1024;
const MAX_STREAMS: usize = 16;
/// Connected but no frame for this long = the service cannot read the camera.
pub const NO_FRAME_AFTER: Duration = Duration::from_secs(3);
/// While no frame arrives, drop the connection and dial again every this often.
const AUTO_RETRY_EVERY: Duration = Duration::from_secs(6);
const POLL_TICK: Duration = Duration::from_millis(200);
/// Longest silence tolerated inside a frame; an idle service is handled separately.
const READ_TIMEOUT: Duration = Duration::from_secs(2);
/// How often an idle connection looks for a reconnect request.
const IDLE_TICK: Duration = Duration::from_millis(100);
/// One decode stats line this often while frames flow (never when idle).
const STATS_EVERY: Duration = Duration::from_secs(5);
/// Weight of a new sample in the decode/lag moving averages.
const EMA_ALPHA: f32 = 0.2;

#[derive(Clone, Copy, Debug)]
pub struct CameraMeta {
    pub fx: f32,
    pub fy: f32,
    pub cx: f32,
    pub cy: f32,
    pub width: u32,
    pub height: u32,
}

impl Default for CameraMeta {
    fn default() -> Self {
        // DC1: D2C aligned depth, 640x480 color intrinsics.
        Self {
            fx: 489.936,
            fy: 489.936,
            cx: 318.521,
            cy: 216.277,
            width: 640,
            height: 480,
        }
    }
}

#[derive(Clone, Debug)]
pub struct ColorFrame {
    pub width: usize,
    pub height: usize,
    pub rgb: Vec<u8>,
}

#[derive(Clone, Debug)]
pub struct DepthFrame {
    pub width: usize,
    pub height: usize,
    pub mm: Vec<u16>,
}

/// Structured-light (IR) image, raw u16 intensity.
#[derive(Clone, Debug)]
pub struct IrFrame {
    pub width: usize,
    pub height: usize,
    pub raw: Vec<u16>,
}

#[derive(Clone, Debug)]
pub struct Frame {
    pub seq: u64,
    pub ts_ns: u64,
    pub color: Option<ColorFrame>,
    pub depth: Option<DepthFrame>,
    pub ir: Option<IrFrame>,
}

/// One stream exactly as it came off the wire, still encoded.
struct RawStream {
    sid: u8,
    fmt: u8,
    width: usize,
    height: usize,
    payload: Vec<u8>,
}

/// A complete frame before decoding: the reader's only output.
struct RawFrame {
    seq: u64,
    ts_ns: u64,
    streams: Vec<RawStream>,
    /// Descriptor sizes, for the byte counter.
    bytes: usize,
}

impl RawFrame {
    fn decode(self) -> (Frame, usize) {
        let mut frame = Frame {
            seq: self.seq,
            ts_ns: self.ts_ns,
            color: None,
            depth: None,
            ir: None,
        };

        for s in self.streams {
            let pixels = s.width.saturating_mul(s.height);
            match s.sid {
                3 => {
                    // COLOR: 2 = RGB24, 3 = JPEG.
                    if s.fmt == 2 && s.payload.len() >= pixels * 3 {
                        let mut rgb = s.payload;
                        rgb.truncate(pixels * 3);
                        frame.color = Some(ColorFrame {
                            width: s.width,
                            height: s.height,
                            rgb,
                        });
                    } else if s.fmt == 3 {
                        match image::load_from_memory(&s.payload) {
                            Ok(img) => {
                                let rgb = img.to_rgb8();
                                frame.color = Some(ColorFrame {
                                    width: rgb.width() as usize,
                                    height: rgb.height() as usize,
                                    rgb: rgb.into_raw(),
                                });
                            }
                            Err(err) => eprintln!("[cam] JPEG decode failed: {err}"),
                        }
                    }
                }
                1 => {
                    // DEPTH: 1 = U16_MM (little-endian millimetres).
                    if s.payload.len() >= pixels * 2 {
                        let mm = s
                            .payload
                            .chunks_exact(2)
                            .take(pixels)
                            .map(|c| u16::from_le_bytes([c[0], c[1]]))
                            .collect();
                        frame.depth = Some(DepthFrame {
                            width: s.width,
                            height: s.height,
                            mm,
                        });
                    }
                }
                2 => {
                    // IR (structured light): 5 = U16 little-endian intensity.
                    if s.fmt == 5 && s.payload.len() >= pixels * 2 {
                        let raw = s
                            .payload
                            .chunks_exact(2)
                            .take(pixels)
                            .map(|c| u16::from_le_bytes([c[0], c[1]]))
                            .collect();
                        frame.ir = Some(IrFrame {
                            width: s.width,
                            height: s.height,
                            raw,
                        });
                    }
                }
                _ => {
                    // Unknown streams are consumed but ignored.
                }
            }
        }

        (frame, self.bytes)
    }
}

/// Single-slot mailbox. `put` never blocks and replaces an older value, which is
/// what keeps a slow consumer (the JPEG decoder) from queueing up old frames.
struct Latest<T> {
    slot: Mutex<LatestSlot<T>>,
    cv: Condvar,
}

struct LatestSlot<T> {
    value: Option<T>,
    #[cfg(test)]
    replaced: u64,
}

impl<T> Latest<T> {
    fn new() -> Self {
        Self {
            slot: Mutex::new(LatestSlot {
                value: None,
                #[cfg(test)]
                replaced: 0,
            }),
            cv: Condvar::new(),
        }
    }

    /// Store `value`. True if an undecoded older value was replaced.
    fn put(&self, value: T) -> bool {
        let mut slot = self.slot.lock().unwrap();
        let replaced = slot.value.replace(value).is_some();
        #[cfg(test)]
        if replaced {
            slot.replaced += 1;
        }
        drop(slot);
        self.cv.notify_one();
        replaced
    }

    /// Wait up to `timeout` for a value; None if none arrived.
    fn take_timeout(&self, timeout: Duration) -> Option<T> {
        let mut slot = self.slot.lock().unwrap();
        if slot.value.is_none() {
            slot = self.cv.wait_timeout(slot, timeout).unwrap().0;
        }
        slot.value.take()
    }

    #[cfg(test)]
    fn replaced(&self) -> u64 {
        self.slot.lock().unwrap().replaced
    }
}

#[derive(Clone, Debug)]
pub enum ConnState {
    Connecting,
    Connected,
    Disconnected(String),
}

#[derive(Clone, Debug)]
pub struct CameraStatus {
    pub state: ConnState,
    /// Frames delivered to the UI.
    pub frames: u64,
    pub bytes: u64,
    pub last_seq: u64,
    /// Complete frames read off the socket, decoded or not.
    pub received: u64,
    /// Raw frames replaced in the mailbox before the decoder took them.
    pub dropped: u64,
    /// Smoothed decode time per frame.
    pub decode_ms: f32,
    /// Smoothed wall-clock age of a frame when it was stored.
    pub lag_ms: Option<f32>,
}

impl Default for CameraStatus {
    fn default() -> Self {
        Self {
            state: ConnState::Connecting,
            frames: 0,
            bytes: 0,
            last_seq: 0,
            received: 0,
            dropped: 0,
            decode_ms: 0.0,
            lag_ms: None,
        }
    }
}

/// What the video link is doing, as far as the user needs to know.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LinkPhase {
    /// Dialling, or just connected and waiting for the first frame.
    Connecting,
    /// The service cannot be reached.
    Down(String),
    /// Connected, but no frames for a while: the service is not getting
    /// images from the camera (another program may hold it).
    NoFrames,
    Live,
}

#[derive(Clone, Debug)]
pub struct LinkReport {
    pub phase: LinkPhase,
    /// Seconds without a frame on this connection (0 when not connected).
    pub quiet_secs: f32,
    /// Seconds until the next automatic reconnect (only while `NoFrames`).
    pub next_retry_secs: Option<f32>,
    /// Automatic reconnects done so far.
    pub auto_retries: u32,
    /// Manual refreshes requested so far.
    pub refreshes: u32,
    /// A known camera-holding program seen running while there are no frames.
    pub holder: Option<String>,
}

/// Seconds between automatic reconnects: base, 2x, 4x, 8x, then 10x. Every
/// retry leaves one idle connection on a service that has no frames (it only
/// notices a closed socket when it next sends), so the rate must fall off.
fn retry_delay(base: Duration, tries: u32) -> Duration {
    const STEPS: [u32; 5] = [1, 2, 4, 8, 10];
    base * STEPS[(tries as usize).min(STEPS.len() - 1)]
}

/// Exponential moving average; the first sample seeds it.
fn ema(prev: f32, sample: f32) -> f32 {
    if prev <= 0.0 {
        sample
    } else {
        prev + EMA_ALPHA * (sample - prev)
    }
}

fn classify(
    state: &ConnState,
    quiet: Option<Duration>,
    frames_this_conn: u64,
    retries: u32,
) -> LinkPhase {
    // After an automatic retry that has still produced no frame, keep saying so
    // instead of flipping back to "connecting" on every redial.
    let still_dry = retries > 0 && frames_this_conn == 0;
    match state {
        ConnState::Connecting if still_dry => LinkPhase::NoFrames,
        ConnState::Connecting => LinkPhase::Connecting,
        ConnState::Disconnected(why) => LinkPhase::Down(why.clone()),
        ConnState::Connected => match quiet {
            Some(q) if q >= NO_FRAME_AFTER => LinkPhase::NoFrames,
            _ if still_dry => LinkPhase::NoFrames,
            _ if frames_this_conn == 0 => LinkPhase::Connecting,
            _ => LinkPhase::Live,
        },
    }
}

/// Connection health, shared by the reader thread, the watchdog and the UI.
#[derive(Default)]
struct Health {
    connected_at: Option<Instant>,
    last_frame_at: Option<Instant>,
    frames_this_conn: u64,
    /// Automatic reconnects since a frame last arrived or the user refreshed.
    auto_retries: u32,
    total_auto: u32,
    refreshes: u32,
    holder: Option<String>,
    holder_checked: Option<Instant>,
}

impl Health {
    /// Time since the connection was made or the last frame arrived, whichever is later.
    fn quiet(&self, now: Instant) -> Option<Duration> {
        let base = match (self.connected_at, self.last_frame_at) {
            (Some(c), Some(f)) => Some(c.max(f)),
            (Some(c), None) => Some(c),
            _ => None,
        };
        base.map(|b| now.saturating_duration_since(b))
    }
}

struct Shared {
    /// Decoded frames for the UI, newest only.
    latest: Mutex<Option<Arc<Frame>>>,
    /// Raw frames handed from the reader to the decoder, newest only.
    raw: Latest<RawFrame>,
    status: Mutex<CameraStatus>,
    meta: Mutex<Option<CameraMeta>>,
    health: Mutex<Health>,
    /// Clone of the live socket, so the watchdog can cut a connection that is blocked in a read.
    sock: Mutex<Option<TcpStream>>,
    /// The user asked for a refresh.
    refresh: AtomicBool,
    /// Wakes the reader thread out of its back-off sleep.
    wake: AtomicBool,
    /// The last disconnect was our own cut (refresh or automatic retry), not a failure.
    deliberate: AtomicBool,
    holder_busy: AtomicBool,
    retry_base: Duration,
    /// Looks for a program that may hold the camera. Replaceable in tests.
    probe: fn() -> Option<String>,
    /// Test-only: simulate a slow decoder to prove link health ignores it.
    #[cfg(test)]
    decode_delay_ms: AtomicU64,
}

impl Shared {
    fn new(retry_base: Duration, probe: fn() -> Option<String>) -> Self {
        Self {
            latest: Mutex::new(None),
            raw: Latest::new(),
            status: Mutex::new(CameraStatus::default()),
            meta: Mutex::new(None),
            health: Mutex::new(Health::default()),
            sock: Mutex::new(None),
            refresh: AtomicBool::new(false),
            wake: AtomicBool::new(false),
            deliberate: AtomicBool::new(false),
            holder_busy: AtomicBool::new(false),
            retry_base,
            probe,
            #[cfg(test)]
            decode_delay_ms: AtomicU64::new(0),
        }
    }

    fn set_state(&self, state: ConnState) {
        self.status.lock().unwrap().state = state;
    }

    /// A complete frame was read. Link health follows this, not the decoder, so a
    /// slow decode can never look like a dead camera to the watchdog.
    fn note_received(&self) {
        self.status.lock().unwrap().received += 1;
        let mut h = self.health.lock().unwrap();
        h.last_frame_at = Some(Instant::now());
        h.frames_this_conn += 1;
        h.auto_retries = 0;
        h.holder = None;
    }

    /// Hand a raw frame to the decoder, replacing one it has not taken yet.
    fn push_raw(&self, raw: RawFrame) {
        if self.raw.put(raw) {
            self.status.lock().unwrap().dropped += 1;
        }
    }

    fn store(&self, frame: Frame, bytes: usize, decode: Duration) {
        let now_ns = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let lag_ms = (now_ns.saturating_sub(frame.ts_ns as u128) as f64 / 1e6) as f32;

        let mut status = self.status.lock().unwrap();
        status.frames += 1;
        status.bytes += bytes as u64;
        status.last_seq = frame.seq;
        status.decode_ms = ema(status.decode_ms, decode.as_secs_f32() * 1000.0);
        status.lag_ms = Some(match status.lag_ms {
            Some(prev) => prev + EMA_ALPHA * (lag_ms.max(0.0) - prev),
            None => lag_ms.max(0.0),
        });
        drop(status);

        // Replace, never queue. A slow renderer must not increase latency.
        *self.latest.lock().unwrap() = Some(Arc::new(frame));
    }

    /// Close the live socket so the reader thread reconnects. False if there was none.
    fn cut(&self, why: &str) -> bool {
        let sock = self.sock.lock().unwrap().take();
        match sock {
            Some(s) => {
                self.deliberate.store(true, Ordering::Relaxed);
                let _ = s.shutdown(Shutdown::Both);
                eprintln!("[cam] reconnecting: {why}");
                true
            }
            None => false,
        }
    }
}

/// Cloneable handle used by the Bevy world.
#[derive(Clone)]
pub struct CameraClient {
    shared: Arc<Shared>,
    stop: Arc<AtomicBool>,
}

impl CameraClient {
    pub fn spawn(addr: impl Into<String>) -> Self {
        let base = std::env::var("NERO_CAM_RETRY_S")
            .ok()
            .and_then(|v| v.parse::<f32>().ok())
            .map(|s| Duration::from_secs_f32(s.clamp(1.0, 60.0)))
            .unwrap_or(AUTO_RETRY_EVERY);
        Self::spawn_with(addr, base, find_holder)
    }

    fn spawn_with(
        addr: impl Into<String>,
        retry_base: Duration,
        probe: fn() -> Option<String>,
    ) -> Self {
        let shared = Arc::new(Shared::new(retry_base, probe));
        let stop = Arc::new(AtomicBool::new(false));
        let addr = addr.into();

        let (s, st) = (shared.clone(), stop.clone());
        thread::Builder::new()
            .name("nero-camera-tcp".to_string())
            .spawn(move || run(addr, s, st))
            .expect("failed to spawn camera thread");

        let (s, st) = (shared.clone(), stop.clone());
        thread::Builder::new()
            .name("nero-camera-decode".to_string())
            .spawn(move || decode_loop(s, st))
            .expect("failed to spawn camera decoder");

        let (s, st) = (shared.clone(), stop.clone());
        thread::Builder::new()
            .name("nero-camera-watchdog".to_string())
            .spawn(move || watchdog(s, st))
            .expect("failed to spawn camera watchdog");

        Self { shared, stop }
    }

    /// Take the newest frame, if the render loop has not consumed it yet.
    pub fn take_frame(&self) -> Option<Arc<Frame>> {
        self.shared.latest.lock().unwrap().take()
    }

    pub fn status(&self) -> CameraStatus {
        self.shared.status.lock().unwrap().clone()
    }

    pub fn meta(&self) -> Option<CameraMeta> {
        *self.shared.meta.lock().unwrap()
    }

    /// Drop the connection and dial again at once, and restart the automatic
    /// retry schedule. This only repairs the link to the service; a service
    /// that failed to open the camera has to be restarted.
    pub fn refresh(&self) {
        {
            let mut h = self.shared.health.lock().unwrap();
            h.refreshes += 1;
            h.auto_retries = 0;
        }
        self.shared.refresh.store(true, Ordering::Relaxed);
    }

    pub fn link(&self) -> LinkReport {
        let state = self.shared.status.lock().unwrap().state.clone();
        let h = self.shared.health.lock().unwrap();
        let quiet = h.quiet(Instant::now());
        let phase = classify(&state, quiet, h.frames_this_conn, h.auto_retries);
        let next_retry_secs = match (&phase, quiet) {
            (LinkPhase::NoFrames, Some(q)) => Some(
                retry_delay(self.shared.retry_base, h.auto_retries)
                    .saturating_sub(q)
                    .as_secs_f32(),
            ),
            _ => None,
        };
        LinkReport {
            phase,
            quiet_secs: quiet.map_or(0.0, |q| q.as_secs_f32()),
            next_retry_secs,
            auto_retries: h.total_auto,
            refreshes: h.refreshes,
            holder: h.holder.clone(),
        }
    }
}

impl Drop for CameraClient {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

/// Programs known to take the camera away from the capture service. Add more
/// with `NERO_CAM_HOLDERS=name.exe,other.exe`.
fn holder_names() -> Vec<String> {
    let mut names = vec!["OrbbecViewer.exe".to_string()];
    if let Ok(extra) = std::env::var("NERO_CAM_HOLDERS") {
        names.extend(
            extra
                .split(',')
                .map(|s| s.trim().to_string())
                .filter(|s| !s.is_empty()),
        );
    }
    names
}

/// `tasklist /FO CSV /NH` prints `"Image.exe","1234",...`.
fn holder_in_tasklist(text: &str, names: &[String]) -> Option<String> {
    let lower = text.to_ascii_lowercase();
    names
        .iter()
        .find(|n| lower.contains(&format!("\"{}\"", n.to_ascii_lowercase())))
        .cloned()
}

fn find_holder() -> Option<String> {
    use std::os::windows::process::CommandExt;
    let out = std::process::Command::new("tasklist")
        .args(["/FO", "CSV", "/NH"])
        .creation_flags(0x0800_0000) // CREATE_NO_WINDOW
        .output()
        .ok()?;
    holder_in_tasklist(&String::from_utf8_lossy(&out.stdout), &holder_names())
}

/// Cuts the connection when the user asks for a refresh or when no frame has
/// arrived for too long, and looks for a program that may hold the camera.
fn watchdog(shared: Arc<Shared>, stop: Arc<AtomicBool>) {
    while !stop.load(Ordering::Relaxed) {
        thread::sleep(POLL_TICK);

        if shared.refresh.swap(false, Ordering::Relaxed) {
            if !shared.cut("manual refresh") {
                // Not connected: the reader is sleeping in its back-off. Wake it.
                shared.wake.store(true, Ordering::Relaxed);
            }
            continue;
        }

        let connected = matches!(shared.status.lock().unwrap().state, ConnState::Connected);
        let (quiet, checked) = {
            let h = shared.health.lock().unwrap();
            (h.quiet(Instant::now()), h.holder_checked)
        };
        let no_frames = connected && quiet.map_or(false, |q| q >= NO_FRAME_AFTER);
        // Still without a frame after an automatic redial: keep looking, and keep what was found.
        let dry = {
            let h = shared.health.lock().unwrap();
            connected && h.frames_this_conn == 0 && h.auto_retries > 0
        };

        if connected {
            // Decide and cut under one lock acquisition. Reading `quiet` first and
            // locking again later would let the reader thread reconnect in between,
            // and this would cut the brand-new connection on stale numbers. The
            // reader's `store()` takes the same lock to clear the count, so a frame
            // on the new connection can only reset it after this increment.
            let mut h = shared.health.lock().unwrap();
            let due = h
                .quiet(Instant::now())
                .map_or(false, |q| q >= retry_delay(shared.retry_base, h.auto_retries));
            if due && shared.cut("no frames, automatic retry") {
                h.auto_retries += 1;
                h.total_auto += 1;
            }
        }

        // The holder is cleared only when a frame arrives (Shared::store), never by a redial.
        if (no_frames || dry)
            && checked.map_or(true, |t| t.elapsed() >= Duration::from_secs(5))
            && !shared.holder_busy.swap(true, Ordering::Relaxed)
        {
            shared.health.lock().unwrap().holder_checked = Some(Instant::now());
            let s = shared.clone();
            // tasklist takes a few hundred ms; keep the watchdog responsive.
            thread::spawn(move || {
                let found = (s.probe)();
                s.health.lock().unwrap().holder = found;
                s.holder_busy.store(false, Ordering::Relaxed);
            });
        }
    }
}

fn dial(addr: &str) -> std::io::Result<TcpStream> {
    use std::net::ToSocketAddrs;
    let mut last = std::io::Error::new(std::io::ErrorKind::NotFound, "address did not resolve");
    for a in addr.to_socket_addrs()? {
        match TcpStream::connect_timeout(&a, Duration::from_secs(2)) {
            Ok(s) => return Ok(s),
            Err(e) => last = e,
        }
    }
    Err(last)
}

fn run(addr: String, shared: Arc<Shared>, stop: Arc<AtomicBool>) {
    let mut backoff = Duration::from_millis(500);

    while !stop.load(Ordering::Relaxed) {
        shared.set_state(ConnState::Connecting);
        eprintln!("[cam] connecting to {addr}");

        match dial(&addr) {
            Ok(stream) => {
                let _ = stream.set_nodelay(true);
                let _ = stream.set_read_timeout(Some(READ_TIMEOUT));
                *shared.sock.lock().unwrap() = stream.try_clone().ok();
                {
                    let mut h = shared.health.lock().unwrap();
                    h.connected_at = Some(Instant::now());
                    h.frames_this_conn = 0;
                }
                shared.deliberate.store(false, Ordering::Relaxed);
                shared.set_state(ConnState::Connected);
                eprintln!("[cam] connected");

                let result = read_stream(stream, &shared, &stop);

                shared.sock.lock().unwrap().take();
                shared.health.lock().unwrap().connected_at = None;
                let deliberate = shared.deliberate.swap(false, Ordering::Relaxed);
                match result {
                    Err(_) if deliberate => shared.set_state(ConnState::Connecting),
                    Err(err) => {
                        eprintln!("[cam] stream ended: {err}");
                        shared.set_state(ConnState::Disconnected(format!("{:?}", err.kind())));
                    }
                    Ok(()) => {}
                }
                backoff = Duration::from_millis(500);
                if deliberate {
                    continue; // our own cut: dial again at once
                }
            }
            Err(err) => {
                shared.set_state(ConnState::Disconnected(format!("{:?}", err.kind())));
                eprintln!("[cam] connect failed: {err}");
            }
        }

        // Back off, but wake at once if the user asks for a refresh.
        let until = Instant::now() + backoff;
        let mut woken = false;
        while Instant::now() < until && !stop.load(Ordering::Relaxed) {
            if shared.wake.swap(false, Ordering::Relaxed) {
                woken = true;
                break;
            }
            thread::sleep(Duration::from_millis(50));
        }
        backoff = if woken {
            Duration::from_millis(500)
        } else {
            (backoff * 2).min(Duration::from_secs(3))
        };
    }

    eprintln!("[cam] reader stopped");
}
fn read_stream(
    stream: TcpStream,
    shared: &Arc<Shared>,
    stop: &Arc<AtomicBool>,
) -> std::io::Result<()> {
    let mut reader = BufReader::new(stream);

    // The first line is metadata. It can be large because it includes intrinsics.
    let mut meta_line = String::new();
    reader.read_line(&mut meta_line)?;
    if meta_line.trim().is_empty() {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            "empty metadata line",
        ));
    }
    let meta = parse_meta(&meta_line);
    *shared.meta.lock().unwrap() = Some(meta);

    loop {
        if stop.load(Ordering::Relaxed) {
            return Ok(());
        }

        // Wait for the next frame. An idle service (it has no images) is not an
        // error: peek without consuming, and only read once bytes are there, so
        // a timeout can never cut a frame in half. `shutdown()` from another
        // thread does not wake a blocked read on Windows, so wake up often and
        // look for a reconnect request instead.
        let _ = reader.get_ref().set_read_timeout(Some(IDLE_TICK));
        loop {
            if stop.load(Ordering::Relaxed) {
                return Ok(());
            }
            if shared.deliberate.load(Ordering::Relaxed) {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::Interrupted,
                    "reconnect requested",
                ));
            }
            match reader.fill_buf() {
                Ok([]) => {
                    return Err(std::io::Error::new(
                        std::io::ErrorKind::UnexpectedEof,
                        "service closed the connection",
                    ));
                }
                Ok(_) => break,
                Err(e)
                    if matches!(
                        e.kind(),
                        std::io::ErrorKind::TimedOut | std::io::ErrorKind::WouldBlock
                    ) => {}
                Err(e) => return Err(e),
            }
        }
        // Bytes are arriving: allow a slow frame its full time.
        let _ = reader.get_ref().set_read_timeout(Some(READ_TIMEOUT));

        let mut header = [0u8; HEADER_SIZE];
        reader.read_exact(&mut header)?;

        if &header[0..4] != FRAME_MAGIC {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "bad NRC1 frame magic",
            ));
        }

        let version = u16::from_le_bytes([header[4], header[5]]);
        if version != 1 {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                format!("unsupported NRC1 version {version}"),
            ));
        }

        let count = u16::from_le_bytes([header[6], header[7]]) as usize;
        if count == 0 || count > MAX_STREAMS {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                format!("invalid stream count {count}"),
            ));
        }

        let seq = u64::from_le_bytes(header[8..16].try_into().unwrap());
        let ts_ns = u64::from_le_bytes(header[16..24].try_into().unwrap());
        let total_payload = u32::from_le_bytes(header[24..28].try_into().unwrap()) as usize;

        if total_payload > MAX_PAYLOAD {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                format!("frame payload too large: {total_payload}"),
            ));
        }

        let mut descriptors = Vec::with_capacity(count);
        for _ in 0..count {
            let mut d = [0u8; DESC_SIZE];
            reader.read_exact(&mut d)?;
            descriptors.push((
                d[0],                                                    // stream id
                d[1],                                                    // format
                u16::from_le_bytes([d[4], d[5]]) as usize,               // width
                u16::from_le_bytes([d[6], d[7]]) as usize,               // height
                u32::from_le_bytes([d[8], d[9], d[10], d[11]]) as usize, // size
            ));
        }

        let mut streams = Vec::with_capacity(descriptors.len());
        let mut bytes_read = 0usize;

        for (sid, fmt, width, height, size) in descriptors {
            if size > MAX_PAYLOAD {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    format!("stream {sid} payload too large: {size}"),
                ));
            }
            let pixels = width.saturating_mul(height);
            if pixels > 4096 * 4096 {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    format!("stream {sid} dimensions too large: {width}x{height}"),
                ));
            }

            let mut payload = vec![0u8; size];
            reader.read_exact(&mut payload)?;
            bytes_read += size;
            streams.push(RawStream {
                sid,
                fmt,
                width,
                height,
                payload,
            });
        }

        // The frame is complete: that, not the decode, is what keeps the link healthy.
        shared.note_received();
        shared.push_raw(RawFrame {
            seq,
            ts_ns,
            streams,
            bytes: bytes_read,
        });
    }
}

/// Decodes the newest raw frame and measures its own work. It never blocks the
/// reader and never lets a backlog grow: `Latest` keeps one frame.
fn decode_loop(shared: Arc<Shared>, stop: Arc<AtomicBool>) {
    let mut window = Instant::now();
    let mut decode_sum_ms = 0.0f64;
    let mut decoded = 0u64;
    let mut last_received = 0u64;
    let mut last_dropped = 0u64;

    while !stop.load(Ordering::Relaxed) {
        let raw = match shared.raw.take_timeout(Duration::from_millis(200)) {
            Some(raw) => raw,
            None => continue,
        };

        let started = Instant::now();
        let (frame, bytes) = raw.decode();
        #[cfg(test)]
        slow_decode(&shared);
        let decode = started.elapsed();
        shared.store(frame, bytes, decode);

        decode_sum_ms += decode.as_secs_f64() * 1000.0;
        decoded += 1;

        if window.elapsed() >= STATS_EVERY {
            let (received, dropped, lag) = {
                let status = shared.status.lock().unwrap();
                (status.received, status.dropped, status.lag_ms)
            };
            eprintln!(
                "[cam] decode avg {:.1} ms, received {}, dropped {}, lag {} ms",
                decode_sum_ms / decoded as f64,
                received - last_received,
                dropped - last_dropped,
                lag.map_or("--".to_string(), |ms| format!("{ms:.0}")),
            );
            last_received = received;
            last_dropped = dropped;
            decode_sum_ms = 0.0;
            decoded = 0;
            window = Instant::now();
        }
    }
}

/// Test-only: make the decoder artificially slow. Compiled out of production.
#[cfg(test)]
fn slow_decode(shared: &Shared) {
    let delay = shared.decode_delay_ms.load(Ordering::Relaxed);
    if delay > 0 {
        thread::sleep(Duration::from_millis(delay));
    }
}

fn parse_meta(line: &str) -> CameraMeta {
    let fallback = CameraMeta::default();
    let value: Value = match serde_json::from_str(line.trim()) {
        Ok(value) => value,
        Err(err) => {
            eprintln!("[cam] metadata JSON parse failed: {err}");
            return fallback;
        }
    };

    let intr = value
        .get("intrinsics")
        .and_then(|v| v.get("color_intrinsic"));

    let get_f32 = |key: &str, default: f32| -> f32 {
        intr.and_then(|v| v.get(key))
            .and_then(|v| v.as_f64())
            .map(|v| v as f32)
            .unwrap_or(default)
    };
    let get_u32 = |key: &str, default: u32| -> u32 {
        intr.and_then(|v| v.get(key))
            .and_then(|v| v.as_u64())
            .map(|v| v as u32)
            .unwrap_or(default)
    };

    CameraMeta {
        fx: get_f32("fx", fallback.fx),
        fy: get_f32("fy", fallback.fy),
        cx: get_f32("cx", fallback.cx),
        cy: get_f32("cy", fallback.cy),
        width: get_u32("width", fallback.width),
        height: get_u32("height", fallback.height),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;
    use std::net::TcpListener;
    use std::sync::atomic::AtomicUsize;

    const B: Duration = Duration::from_secs(6);

    fn no_holder() -> Option<String> {
        None
    }

    fn fake_holder() -> Option<String> {
        Some("FakeViewer.exe".to_string())
    }

    #[test]
    fn retry_delay_backs_off_and_levels_off() {
        let secs: Vec<u64> = (0..8).map(|n| retry_delay(B, n).as_secs()).collect();
        assert_eq!(secs, [6, 12, 24, 48, 60, 60, 60, 60]);
    }

    #[test]
    fn classify_reports_the_right_phase() {
        let s = Duration::from_secs;
        assert_eq!(classify(&ConnState::Connecting, None, 0, 0), LinkPhase::Connecting);
        assert_eq!(
            classify(&ConnState::Disconnected("ConnectionRefused".into()), None, 0, 0),
            LinkPhase::Down("ConnectionRefused".into())
        );
        // Just connected, nothing yet: not a problem until 3 s have passed.
        assert_eq!(classify(&ConnState::Connected, Some(s(1)), 0, 0), LinkPhase::Connecting);
        assert_eq!(classify(&ConnState::Connected, Some(s(3)), 0, 0), LinkPhase::NoFrames);
        // Flowing, then silent: also NoFrames.
        assert_eq!(classify(&ConnState::Connected, Some(s(0)), 40, 0), LinkPhase::Live);
        assert_eq!(classify(&ConnState::Connected, Some(s(5)), 40, 0), LinkPhase::NoFrames);
    }

    #[test]
    fn a_redial_that_stays_dry_keeps_saying_no_frames() {
        let s = Duration::from_secs;
        // Mid-redial and just after it: no flicker back to "connecting".
        assert_eq!(classify(&ConnState::Connecting, None, 0, 1), LinkPhase::NoFrames);
        assert_eq!(classify(&ConnState::Connected, Some(s(0)), 0, 1), LinkPhase::NoFrames);
        // The first frame ends it (store() also clears the retry count).
        assert_eq!(classify(&ConnState::Connected, Some(s(0)), 1, 0), LinkPhase::Live);
        // A real outage is still reported as such.
        assert_eq!(
            classify(&ConnState::Disconnected("ConnectionRefused".into()), None, 0, 2),
            LinkPhase::Down("ConnectionRefused".into())
        );
    }

    #[test]
    fn holder_is_found_by_exact_image_name() {
        let names = vec!["OrbbecViewer.exe".to_string(), "obs64.exe".to_string()];
        let list = "\"System\",\"4\",\"Services\",\"0\",\"16 K\"\r\n\
                    \"orbbecviewer.exe\",\"43484\",\"Console\",\"1\",\"120,000 K\"\r\n";
        assert_eq!(holder_in_tasklist(list, &names).as_deref(), Some("OrbbecViewer.exe"));
        let other = "\"MyOrbbecViewer.exe.bak\",\"1\",\"Console\",\"1\",\"1 K\"\r\n";
        assert_eq!(holder_in_tasklist(other, &names), None);
        assert_eq!(holder_in_tasklist("", &names), None);
    }

    /// A service that accepts clients, sends the metadata line and then nothing,
    /// like a capture service that cannot read the camera.
    fn silent_service() -> (String, Arc<AtomicUsize>) {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap().to_string();
        let accepted = Arc::new(AtomicUsize::new(0));
        let n = accepted.clone();
        thread::spawn(move || {
            let mut keep = Vec::new();
            for s in listener.incoming().flatten() {
                n.fetch_add(1, Ordering::SeqCst);
                let mut s2 = s.try_clone().unwrap();
                let _ = s2.write_all(b"{\"magic\":\"NERO-CAM\",\"version\":1}\n");
                keep.push(s); // hold it open and silent
            }
        });
        (addr, accepted)
    }

    fn wait_for(what: &str, secs: u64, mut ok: impl FnMut() -> bool) {
        let end = Instant::now() + Duration::from_secs(secs);
        while Instant::now() < end {
            if ok() {
                return;
            }
            thread::sleep(Duration::from_millis(50));
        }
        panic!("timed out waiting for: {what}");
    }

    #[test]
    fn silent_service_is_reported_and_retried_automatically() {
        let (addr, accepted) = silent_service();
        let cam = CameraClient::spawn_with(addr, Duration::from_millis(700), no_holder);
        wait_for("first connection", 5, || accepted.load(Ordering::SeqCst) >= 1);
        wait_for("NoFrames phase", 8, || cam.link().phase == LinkPhase::NoFrames);
        // The retry timer is below the NoFrames threshold here, so it keeps
        // redialling on its own.
        wait_for("automatic redial", 10, || accepted.load(Ordering::SeqCst) >= 3);
        let l = cam.link();
        assert!(l.auto_retries >= 2, "auto_retries = {}", l.auto_retries);
        assert_eq!(l.refreshes, 0);
        assert!(cam.take_frame().is_none());
    }

    #[test]
    fn refresh_redials_at_once_even_when_the_auto_timer_is_far_off() {
        let (addr, accepted) = silent_service();
        let cam = CameraClient::spawn_with(addr, Duration::from_secs(60), no_holder);
        wait_for("first connection", 5, || accepted.load(Ordering::SeqCst) == 1);
        let t0 = Instant::now();
        cam.refresh();
        wait_for("second connection", 3, || accepted.load(Ordering::SeqCst) >= 2);
        assert!(t0.elapsed() < Duration::from_secs(2), "refresh took {:?}", t0.elapsed());
        assert_eq!(cam.link().refreshes, 1);
        assert_eq!(cam.link().auto_retries, 0, "a refresh restarts the automatic schedule");
        // And again, to be sure it is repeatable.
        cam.refresh();
        wait_for("third connection", 3, || accepted.load(Ordering::SeqCst) >= 3);
    }

    #[test]
    fn refresh_while_the_service_is_down_wakes_the_back_off() {
        // Nothing listens on this port yet.
        let probe = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = probe.local_addr().unwrap().to_string();
        drop(probe);
        let cam = CameraClient::spawn_with(addr.clone(), Duration::from_secs(60), no_holder);
        wait_for("Down phase", 5, || matches!(cam.link().phase, LinkPhase::Down(_)));
        // Let the back-off grow, then bring the service up and refresh.
        thread::sleep(Duration::from_millis(2500));
        let listener = TcpListener::bind(&addr).unwrap();
        let accepted = Arc::new(AtomicUsize::new(0));
        let n = accepted.clone();
        thread::spawn(move || {
            let mut keep = Vec::new();
            for s in listener.incoming().flatten() {
                n.fetch_add(1, Ordering::SeqCst);
                keep.push(s);
            }
        });
        let t0 = Instant::now();
        cam.refresh();
        wait_for("connection after refresh", 3, || accepted.load(Ordering::SeqCst) >= 1);
        assert!(t0.elapsed() < Duration::from_secs(2), "took {:?}", t0.elapsed());
    }

    #[test]
    fn frames_flow_again_after_a_reconnect() {
        // First connection: silent. Second: a real frame. This is the recovery
        // case (the other program let go of the camera).
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap().to_string();
        thread::spawn(move || {
            let mut keep = Vec::new();
            for (i, s) in listener.incoming().flatten().enumerate() {
                let mut w = s.try_clone().unwrap();
                let _ = w.write_all(b"{\"magic\":\"NERO-CAM\",\"version\":1}\n");
                if i >= 1 {
                    // one depth frame, 2x2 u16
                    let payload = [1u8, 0, 2, 0, 3, 0, 4, 0];
                    let mut f = Vec::new();
                    f.extend_from_slice(b"NRC1");
                    f.extend_from_slice(&1u16.to_le_bytes()); // version
                    f.extend_from_slice(&1u16.to_le_bytes()); // count
                    f.extend_from_slice(&7u64.to_le_bytes()); // seq
                    f.extend_from_slice(&0u64.to_le_bytes()); // ts
                    f.extend_from_slice(&(payload.len() as u32).to_le_bytes());
                    f.extend_from_slice(&[1, 1, 0, 0]); // stream 1, fmt 1, flags
                    f.extend_from_slice(&2u16.to_le_bytes());
                    f.extend_from_slice(&2u16.to_le_bytes());
                    f.extend_from_slice(&(payload.len() as u32).to_le_bytes());
                    f.extend_from_slice(&payload);
                    let _ = w.write_all(&f);
                }
                keep.push(s);
            }
        });
        let cam = CameraClient::spawn_with(addr, Duration::from_secs(2), no_holder);
        wait_for("a frame after the automatic reconnect", 12, || cam.take_frame().is_some());
        wait_for("Live phase", 3, || cam.link().phase == LinkPhase::Live);
        // The silent first connection was cut and redialled, and the frame that
        // then arrived cleared the retry count (the report keeps the total).
        assert!(cam.link().auto_retries >= 1);
        assert_eq!(cam.shared.health.lock().unwrap().auto_retries, 0);
    }

    #[test]
    fn the_holder_survives_automatic_redials_and_is_cleared_by_a_frame() {
        // A silent service: every redial stays dry. The probe finds a holder.
        let (addr, accepted) = silent_service();
        let cam = CameraClient::spawn_with(addr, Duration::from_millis(700), fake_holder);
        wait_for("holder found", 10, || cam.link().holder.is_some());
        assert_eq!(cam.link().holder.as_deref(), Some("FakeViewer.exe"));
        // Through several redials it must never disappear while the stream stays dry.
        let before = accepted.load(Ordering::SeqCst);
        let end = Instant::now() + Duration::from_secs(5);
        while Instant::now() < end {
            assert!(cam.link().holder.is_some(), "holder dropped during a redial");
            thread::sleep(Duration::from_millis(20));
        }
        assert!(accepted.load(Ordering::SeqCst) > before, "no redial happened in the window");
    }

    #[test]
    fn latest_keeps_only_the_newest_value() {
        let latest = Latest::new();
        for i in 0..5 {
            latest.put(i);
        }
        assert_eq!(latest.replaced(), 4);
        assert_eq!(latest.take_timeout(Duration::from_millis(50)), Some(4));
        assert_eq!(latest.take_timeout(Duration::from_millis(50)), None);
    }

    #[test]
    fn a_put_wakes_a_waiting_taker() {
        let latest = Arc::new(Latest::new());
        let taker = latest.clone();
        let waiter = thread::spawn(move || taker.take_timeout(Duration::from_secs(2)));
        thread::sleep(Duration::from_millis(50));
        latest.put(7);
        assert_eq!(waiter.join().unwrap(), Some(7));
    }

    /// 64x48 gradient, under 1 KB.
    const JPEG: &[u8] = include_bytes!("testdata/color.jpg");

    fn nrc1(seq: u64, ts_ns: u64, streams: &[(u8, u8, usize, usize, &[u8])]) -> Vec<u8> {
        let total: usize = streams.iter().map(|s| s.4.len()).sum();
        let mut f = Vec::new();
        f.extend_from_slice(b"NRC1");
        f.extend_from_slice(&1u16.to_le_bytes()); // version
        f.extend_from_slice(&(streams.len() as u16).to_le_bytes()); // count
        f.extend_from_slice(&seq.to_le_bytes());
        f.extend_from_slice(&ts_ns.to_le_bytes());
        f.extend_from_slice(&(total as u32).to_le_bytes());
        for (sid, fmt, width, height, payload) in streams {
            f.extend_from_slice(&[*sid, *fmt, 0, 0]); // id, format, flags
            f.extend_from_slice(&(*width as u16).to_le_bytes());
            f.extend_from_slice(&(*height as u16).to_le_bytes());
            f.extend_from_slice(&(payload.len() as u32).to_le_bytes());
        }
        for (_, _, _, _, payload) in streams {
            f.extend_from_slice(payload);
        }
        f
    }

    /// A service sending `frames` frames of JPEG color + depth, spaced by `interval`.
    /// `corrupt_at` replaces one JPEG with bytes that cannot decode.
    fn jpeg_service(frames: u64, interval: Duration, corrupt_at: Option<u64>) -> String {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap().to_string();
        thread::spawn(move || {
            let depth: Vec<u8> = (0..64u16 * 48).flat_map(|i| i.to_le_bytes()).collect();
            let mut keep = Vec::new();
            for s in listener.incoming().flatten() {
                let mut w = s.try_clone().unwrap();
                let _ = w.write_all(b"{\"magic\":\"NERO-CAM\",\"version\":1}\n");
                for seq in 0..frames {
                    if seq > 0 && !interval.is_zero() {
                        thread::sleep(interval);
                    }
                    let color: &[u8] = if corrupt_at == Some(seq) {
                        &[0xff, 0xd8, 0x00, 0x01]
                    } else {
                        JPEG
                    };
                    let frame = nrc1(seq, 0, &[(3, 3, 64, 48, color), (1, 1, 64, 48, &depth)]);
                    let _ = w.write_all(&frame);
                }
                keep.push(s);
            }
        });
        addr
    }

    #[test]
    fn a_burst_of_frames_is_read_while_the_decoder_works() {
        const N: u64 = 60;
        let addr = jpeg_service(N, Duration::ZERO, None);
        let cam = CameraClient::spawn_with(addr, Duration::from_secs(60), no_holder);

        // The reader does no decoding, so it must finish the whole burst quickly
        // even though every frame still has to be decoded afterwards.
        wait_for("all frames read", 5, || cam.status().received >= N);
        assert_eq!(cam.status().received, N);

        let mut delivered = 0u64;
        let mut last = 0u64;
        let mut checked_color = false;
        wait_for("the mailbox to drain", 10, || {
            while let Some(frame) = cam.take_frame() {
                delivered += 1;
                last = frame.seq;
                if let Some(color) = &frame.color {
                    assert_eq!((color.width, color.height), (64, 48));
                    assert_eq!(color.rgb.len(), 64 * 48 * 3);
                    checked_color = true;
                }
                if let Some(depth) = &frame.depth {
                    assert_eq!((depth.width, depth.height), (64, 48));
                    assert_eq!(depth.mm.len(), 64 * 48);
                }
            }
            let status = cam.status();
            status.frames + status.dropped == N
        });
        // The store can win the race with the check above; take whatever is left
        // so the last frame seen is the last one sent.
        while let Some(frame) = cam.take_frame() {
            delivered += 1;
            last = frame.seq;
        }

        let status = cam.status();
        // A raw frame is either decoded (frames) or replaced before decode (dropped),
        // except for the one still waiting in the mailbox.
        assert_eq!(status.frames + status.dropped, status.received);
        assert_eq!(status.received, N);
        assert_eq!(last, N - 1);
        assert!(delivered <= status.frames && delivered > 0);
        assert!(checked_color);
        assert!(status.lag_ms.is_some());
    }

    #[test]
    fn a_corrupt_jpeg_still_delivers_the_frame() {
        // One bad JPEG, then a pause so it cannot be replaced, then a good frame.
        let addr = jpeg_service(2, Duration::from_millis(300), Some(0));
        let cam = CameraClient::spawn_with(addr, Duration::from_secs(60), no_holder);

        wait_for("a frame without colour", 5, || {
            cam.take_frame()
                .map_or(false, |f| f.color.is_none() && f.depth.is_some())
        });
        wait_for("the next frame decodes", 5, || {
            cam.take_frame().map_or(false, |f| f.color.is_some())
        });
        assert!(cam.status().frames >= 2);
        assert_eq!(cam.link().phase, LinkPhase::Live);
    }

    #[test]
    fn slow_decode_does_not_look_like_a_dead_camera() {
        // 5 fps for 6 s with a 3.5 s decode: longer than NO_FRAME_AFTER. If link
        // health followed the decoder the watchdog would cut this stream.
        let addr = jpeg_service(30, Duration::from_millis(200), None);
        let cam = CameraClient::spawn_with(addr, Duration::from_secs(60), no_holder);
        cam.shared.decode_delay_ms.store(3500, Ordering::Relaxed);

        wait_for("frames arriving", 3, || cam.status().received >= 5);
        let end = Instant::now() + Duration::from_secs(4);
        while Instant::now() < end {
            let l = cam.link();
            assert_eq!(l.phase, LinkPhase::Live, "phase = {:?}", l.phase);
            assert_eq!(l.auto_retries, 0, "watchdog cut a stream that is delivering");
            thread::sleep(Duration::from_millis(100));
        }
        assert!(cam.status().received >= 20);
    }
}
