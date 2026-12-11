use crate::{
    coordinates::Coordinates,
    gcode::{self, ParseOptions, Point, Program, TimeParts},
    jog::ManualJog,
    jog_override::{self, JogOverride, JogRecovery},
    probe::{self, Cycle, Stage},
    protocol::{self, Link, Status},
    trace::{RestorePhase, SavedTrace, Trace, TraceRecovery, TraceRestore},
};
use anyhow::{Context, Result, ensure};
use std::{
    collections::VecDeque,
    path::PathBuf,
    sync::{
        Arc, Mutex,
        mpsc::{self, Receiver, Sender},
    },
    thread,
    time::{Duration, Instant},
};

#[derive(Clone, Debug)]
pub enum Action {
    Load {
        name: String,
        text: String,
    },
    Run,
    ProbeSettings(probe::Settings),
    ProbeEnabled(bool),
    ProbeReference(bool),
    Pause,
    Resume,
    DismissPauseMessage(usize),
    Stop,
    Unlock,
    Console(String),
    ListFiles,
    UploadFile {
        path: PathBuf,
    },
    DownloadFile {
        name: String,
        path: PathBuf,
    },
    TraceHull {
        speed: f64,
        boosted: bool,
    },
    TraceSpeed {
        boosted: bool,
    },
    JogSpeed {
        speed: f64,
        boosted: bool,
    },
    CancelTrace,
    Feed(u8),
    #[cfg(test)]
    Jog {
        x: f64,
        y: f64,
        speed: f64,
        step: f64,
    },
    JogInput {
        directions: [i8; 3],
        presses: [i32; 3],
        speed: f64,
        boosted: bool,
        step: f64,
    },
    JogTo {
        x: f64,
        y: f64,
        speed: f64,
        boosted: bool,
    },
    #[cfg(test)]
    FinishJog,
    CancelJog,
    SetCoordinate {
        axis: char,
        value: f64,
    },
    SetWorkPosition {
        x: f64,
        y: f64,
    },
    Connect {
        address: String,
        http: String,
    },
}

#[derive(Clone)]
pub struct Snapshot {
    pub connected: bool,
    pub controller_address: String,
    pub peer_ip: Option<std::net::IpAddr>,
    pub status: Status,
    pub ready: bool,
    pub transferring: bool,
    pub initialized: bool,
    pub name: String,
    pub program: Option<Arc<Program>>,
    pub upload: String,
    pub free: Option<String>,
    pub files: Vec<protocol::RemoteFile>,
    pub files_message: String,
    pub error: Option<String>,
    pub log: VecDeque<String>,
    pub console: Arc<VecDeque<String>>,
    pub console_output: Arc<VecDeque<String>>,
    pub alarm: Option<String>,
    pub tracing: bool,
    pub jog_restarting: bool,
    pub jog_override_supported: Option<bool>,
    pub jog_detecting: bool,
    pub jog_override_active: bool,
    pub feed_override_pending: bool,
    pub job: bool,
    pub probing: bool,
    pub probe_enabled: bool,
    pub probe_reference: bool,
    pub probe_points: Arc<Vec<(Point, f64)>>,
    pub phase: String,
    pub pause_message: Option<usize>,
    pub elapsed: f64,
    pub remaining: f64,
    pub coefficient: f64,
    pub progress: f64,
    pub active: Option<usize>,
    pub timing_uncertain: bool,
    pub options: ParseOptions,
    pub line_numbers: bool,
    pub version: String,
    pub acceleration: [Option<f64>; 2],
    pub z_acceleration: Option<f64>,
    pub planner_blocks: Option<usize>,
    pub modal: String,
}
impl Default for Snapshot {
    fn default() -> Self {
        Self {
            connected: false,
            controller_address: String::new(),
            peer_ip: None,
            status: Status::default(),
            ready: false,
            transferring: false,
            initialized: false,
            name: String::new(),
            program: None,
            upload: "Open a G-code file to begin".into(),
            free: None,
            files: Vec::new(),
            files_message: String::new(),
            error: None,
            log: VecDeque::new(),
            console: Arc::default(),
            console_output: Arc::default(),
            alarm: None,
            tracing: false,
            jog_restarting: false,
            jog_override_supported: None,
            jog_detecting: false,
            jog_override_active: false,
            feed_override_pending: false,
            job: false,
            probing: false,
            probe_enabled: false,
            probe_reference: false,
            probe_points: Arc::default(),
            phase: String::new(),
            pause_message: None,
            elapsed: 0.0,
            remaining: 0.0,
            coefficient: 1.0,
            progress: 0.0,
            active: None,
            timing_uncertain: false,
            options: ParseOptions::default(),
            line_numbers: false,
            version: String::new(),
            acceleration: [None; 2],
            z_acceleration: None,
            planner_blocks: None,
            modal: String::new(),
        }
    }
}
impl Snapshot {
    pub fn can_manage_files(&self) -> bool {
        self.connected
            && self.status.fresh()
            && (self.status.idle() || self.status.state == "Alarm")
            && !self.status.torch
            && !self.job
            && !self.tracing
            && !self.jog_restarting
            && !self.transferring
    }
    pub fn can_run(&self) -> bool {
        self.connected
            && self.initialized
            && self.status.fresh()
            && self.status.override_at.is_some()
            && self.status.idle()
            && self.status.position_known
            && self.status.wco_known
            && !self.status.torch
            && self.ready
            && !self.job
            && !self.transferring
            && !self.tracing
            && !self.jog_restarting
            && !self.jog_override_active
            && !self.feed_override_pending
            && !self.jog_detecting
    }
    pub fn can_jog(&self) -> bool {
        self.connected
            && self.initialized
            && self.acceleration.iter().all(Option::is_some)
            && self.planner_blocks.is_some()
            && self.status.fresh()
            && self.status.position_known
            && self.status.wco_known
            && !self.job
            && !self.transferring
            && !self.tracing
            && (self.status.idle() || self.status.state == "Jog")
    }
    pub fn can_jog_z(&self) -> bool {
        self.can_jog() && self.status.position_has_z && self.z_acceleration.is_some()
    }

    fn jog_lookahead(
        &self,
        direction: Point,
        speed: f64,
        previous: f64,
        ack_delay: f64,
    ) -> Option<JogLookahead> {
        let length = direction.distance(Point::default());
        if length < 1e-12 {
            return None;
        }
        let mut acceleration = f64::INFINITY;
        let mut velocity = speed.max(previous).max(self.status.feed) / 60.0;
        for (component, acceleration_limit, rate) in [
            (
                direction.x.abs() / length,
                self.acceleration[0],
                self.options.rapid.x,
            ),
            (
                direction.y.abs() / length,
                self.acceleration[1],
                self.options.rapid.y,
            ),
            (
                direction.z.abs() / length,
                self.z_acceleration,
                self.options.rapid.z,
            ),
        ] {
            if component > 1e-12 {
                acceleration = acceleration.min(acceleration_limit? / component);
                velocity = velocity.min(rate / 60.0 / component);
            }
        }
        let report_age = self.status.at.map_or(0.0, |at| at.elapsed().as_secs_f64());
        // Keep the stopping distance available even while a report and a pair
        // of command round trips are in flight. Acks include planner backpressure.
        let refill = velocity * velocity / (2.0 * acceleration)
            + velocity * (0.15 + report_age + 2.0 * ack_delay.max(0.01));
        // Reserve slots for the active block, the next packet and an ack in
        // flight. Slow acceleration must enlarge packets, not fill all slots
        // with too little physical distance to reach the requested velocity.
        // An increment boundary can add a shorter block between full packets.
        let packets = self.planner_blocks?.saturating_sub(4).max(2) as f64 / 2.0;
        let segment = (velocity * 0.1)
            .max(velocity * (2.0 * ack_delay + 0.02))
            .max(refill / packets)
            .max(0.001);
        (refill.is_finite() && segment.is_finite()).then_some(JogLookahead { refill, segment })
    }
    fn log(&mut self, text: impl Into<String>) {
        self.log.push_back(text.into());
        while self.log.len() > 200 {
            self.log.pop_front();
        }
    }
    fn console(&mut self, text: impl Into<String>) {
        let text = text.into();
        // Hidden status traffic must not evict commands and replies or change
        // the visible scroll range. Snapshots share unchanged histories.
        if !text.starts_with('<') {
            let output = Arc::make_mut(&mut self.console_output);
            output.push_back(text.clone());
            if output.len() > 1000 {
                output.pop_front();
            }
        }
        let console = Arc::make_mut(&mut self.console);
        console.push_back(text);
        if console.len() > 1000 {
            console.pop_front();
        }
    }
}

#[derive(Clone, Debug)]
struct QueuedCommand {
    text: String,
    trace: bool,
}
impl From<String> for QueuedCommand {
    fn from(text: String) -> Self {
        Self { text, trace: false }
    }
}
impl From<&str> for QueuedCommand {
    fn from(text: &str) -> Self {
        text.to_owned().into()
    }
}
impl std::ops::Deref for QueuedCommand {
    type Target = str;
    fn deref(&self) -> &str {
        &self.text
    }
}
impl std::fmt::Display for QueuedCommand {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.text.fmt(f)
    }
}
impl PartialEq<&str> for QueuedCommand {
    fn eq(&self, other: &&str) -> bool {
        self.text == *other
    }
}

struct JogLookahead {
    refill: f64,
    segment: f64,
}

struct JogRestart {
    started: Instant,
    fence: Option<Instant>,
    polled: Instant,
}

pub struct Controller {
    tx: Option<Sender<Action>>,
    shared: Arc<Mutex<Snapshot>>,
    handle: Option<thread::JoinHandle<()>>,
}
impl Controller {
    pub fn start(address: String, http: String, coordinates_path: Option<PathBuf>) -> Self {
        let (tx, rx) = mpsc::channel();
        let shared = Arc::new(Mutex::new(Snapshot::default()));
        let state = shared.clone();
        let handle = thread::spawn(move || {
            let mut worker = Worker::new(address, http, rx, state);
            if let Some(path) = coordinates_path {
                match JogRecovery::load(path.with_file_name("jog-override.json")) {
                    Ok(recovery) => {
                        worker.jog_override =
                            recovery.get(&worker.address).map(JogOverride::interrupted);
                        worker.s.jog_override_active = worker.jog_override.is_some();
                        worker.jog_recovery = recovery;
                    }
                    Err(e) => {
                        worker.fail(format!("Cannot read jog override recovery state: {e:#}"));
                        // Keep the console usable, but do not start a job with
                        // an unknown borrowed feed register.
                        worker.s.jog_override_active = true;
                    }
                }
                match TraceRecovery::load(path.with_file_name("trace-restore.json")) {
                    Ok(recovery) => {
                        if let Some(saved) = recovery.get(&worker.address) {
                            worker.trace_restore = Some(TraceRestore::interrupted(saved));
                            worker.s.tracing = true;
                            worker.cancel_trace_on_connect = true;
                        }
                        worker.trace_recovery = recovery;
                    }
                    Err(e) => {
                        worker.fail(format!("Cannot read trace recovery state: {e:#}"));
                        *worker.shared.lock().unwrap() = worker.s.clone();
                        return;
                    }
                }
                match Coordinates::load(path) {
                    Ok(coordinates) => worker.coordinates = coordinates,
                    Err(e) => worker.fail(format!("Cannot load saved coordinates: {e:#}")),
                }
            }
            worker.run();
        });
        Self {
            tx: Some(tx),
            shared,
            handle: Some(handle),
        }
    }
    pub fn send(&self, action: Action) {
        if let Some(tx) = &self.tx {
            let _ = tx.send(action);
        }
    }
    pub fn snapshot(&self) -> Snapshot {
        self.shared.lock().unwrap().clone()
    }
}
impl Drop for Controller {
    fn drop(&mut self) {
        if let Some(tx) = self.tx.take() {
            let _ = tx.send(Action::CancelJog);
            drop(tx);
        }
        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
    }
}

#[derive(Clone, Copy, Debug)]
enum PauseState {
    None,
    Holding,
    TurningOff { was_lit: bool, sent: Instant },
    Paused { was_lit: bool },
    Restoring { sent: Instant },
}

#[derive(Default)]
struct Tracker {
    elapsed: f64,
    expected_motion: f64,
    dwell: f64,
    completed: TimeParts,
    fraction: f64,
    last_feed: f64,
    last_rapid: f64,
    restore_time: f64,
    last_index: Option<usize>,
    block_fraction: f64,
}
impl Tracker {
    fn sample(&mut self, program: &Program, status: &Status) -> (Option<usize>, f64) {
        let Some(index) = status
            .line
            .and_then(|n| n.checked_sub(1))
            .filter(|i| *i < program.blocks.len())
        else {
            return (None, self.fraction);
        };
        let block = &program.blocks[index];
        let part = block.fraction_after(
            status.wpos,
            if self.last_index == Some(index) {
                self.block_fraction
            } else {
                0.0
            },
        );
        self.last_index = Some(index);
        self.block_fraction = part;
        let completed = block.before.plus(block.time.scaled(part));
        let delta = completed.minus(self.completed);
        self.expected_motion +=
            delta.feed / self.last_feed.max(0.01) + delta.rapid / self.last_rapid.max(0.01);
        self.dwell += delta.dwell;
        if completed.feed + completed.rapid + completed.dwell
            >= self.completed.feed + self.completed.rapid + self.completed.dwell
        {
            self.completed = completed;
        }
        self.last_feed = status.feed_override;
        self.last_rapid = status.rapid_override;
        let total = program.total.feed + program.total.rapid + program.total.dwell;
        self.fraction = ((self.completed.feed + self.completed.rapid + self.completed.dwell)
            / total.max(1e-9))
        .clamp(0.0, 1.0);
        (Some(index), self.fraction)
    }
    fn coefficient(&self) -> f64 {
        if self.expected_motion < 2.0 {
            1.0
        } else {
            ((self.elapsed - self.dwell - self.restore_time).max(0.0) / self.expected_motion)
                .clamp(0.1, 10.0)
        }
    }
}

enum Transfer {
    Message(String),
    Done(Result<protocol::FileInfo>),
    ProbeDone(Result<(protocol::FileInfo, Arc<Program>)>),
    FilesMessage(String),
    FilesDone(Result<FilesResult>),
}
enum FilesResult {
    Listed(Vec<protocol::RemoteFile>),
    Uploaded {
        name: String,
        info: protocol::FileInfo,
    },
    Downloaded {
        name: String,
        path: PathBuf,
        bytes: usize,
    },
}
#[derive(Clone, Copy, Debug)]
enum CoordinateRecovery {
    Pending,
    Writing,
    Verifying(Instant),
    Ready,
    Failed,
}
struct Worker {
    address: String,
    http: String,
    rx: Receiver<Action>,
    shared: Arc<Mutex<Snapshot>>,
    s: Snapshot,
    link: Option<Link>,
    // A LocalFS Run holds its channel's acknowledgement until the job ends.
    // Console traffic uses its own channel so it remains usable during jobs,
    // initialization, and failed coordinate restoration without stealing acks.
    console_link: Option<Link>,
    console_pending: VecDeque<String>,
    queue: VecDeque<QueuedCommand>,
    pending: Option<(QueuedCommand, Instant)>,
    reconnect: Instant,
    poll: Instant,
    transfer: Option<Receiver<Transfer>>,
    need_upload: bool,
    need_verify: bool,
    failed_transfer: bool,
    pause: PauseState,
    probe: Option<Cycle>,
    probe_settings: probe::Settings,
    compensated: Option<Arc<Program>>,
    uncompensated: Option<Arc<Program>>,
    pending_program_pause: Option<usize>,
    manual_job_hold: bool,
    tracker: Tracker,
    last_tick: Instant,
    jog: Option<ManualJog>,
    jog_override: Option<JogOverride>,
    jog_recovery: JogRecovery,
    jog_probe_after: Instant,
    // User intent is independent of the shared register borrowed by jogging
    // and tracing, and of FluidNC's M2/M30 and soft-reset defaults.
    user_feed: Option<u8>,
    feed_restore_sent: Option<Instant>,
    jog_restart: Option<JogRestart>,
    inches: bool,
    got_units: bool,
    init_started: bool,
    reconcile_job: bool,
    reconcile_pause: bool,
    preview_dirty: bool,
    lost_at: Option<(Instant, bool)>,
    selected_work_system: bool,
    reset_wait: Option<Instant>,
    auto_reports: bool,
    stopping: Option<Instant>,
    trace: Option<Trace>,
    trace_restore: Option<TraceRestore>,
    trace_recovery: TraceRecovery,
    cancel_trace_on_connect: bool,
    coordinates: Coordinates,
    coordinate_recovery: CoordinateRecovery,
    checkpoint_error: bool,
    jog_ack_delay: f64,
}
impl Worker {
    fn new(
        address: String,
        http: String,
        rx: Receiver<Action>,
        shared: Arc<Mutex<Snapshot>>,
    ) -> Self {
        let now = Instant::now();
        let s = Snapshot {
            controller_address: address.clone(),
            ..Default::default()
        };
        Self {
            address,
            http,
            rx,
            shared,
            s,
            link: None,
            console_link: None,
            console_pending: VecDeque::new(),
            queue: VecDeque::new(),
            pending: None,
            reconnect: now,
            poll: now,
            transfer: None,
            need_upload: false,
            need_verify: false,
            failed_transfer: false,
            pause: PauseState::None,
            probe: None,
            probe_settings: probe::Settings::default(),
            compensated: None,
            uncompensated: None,
            pending_program_pause: None,
            manual_job_hold: false,
            tracker: Tracker {
                last_feed: 1.0,
                last_rapid: 1.0,
                ..Default::default()
            },
            last_tick: now,
            jog: None,
            jog_override: None,
            jog_recovery: JogRecovery::default(),
            jog_probe_after: now,
            user_feed: None,
            feed_restore_sent: None,
            jog_restart: None,
            inches: false,
            got_units: false,
            init_started: false,
            reconcile_job: false,
            reconcile_pause: false,
            preview_dirty: false,
            lost_at: None,
            selected_work_system: false,
            reset_wait: None,
            auto_reports: false,
            stopping: None,
            trace: None,
            trace_restore: None,
            trace_recovery: TraceRecovery::default(),
            cancel_trace_on_connect: false,
            coordinates: Coordinates::default(),
            coordinate_recovery: CoordinateRecovery::Pending,
            checkpoint_error: false,
            jog_ack_delay: 0.01,
        }
    }
    fn run(mut self) {
        let mut shutdown: Option<Instant> = None;
        loop {
            let now = Instant::now();
            let dt = now.duration_since(self.last_tick).as_secs_f64();
            self.last_tick = now;
            let restoring_torch = matches!(self.pause, PauseState::Restoring { .. });
            if self.s.job
                && self.s.connected
                && !self.s.probing
                && (self.s.phase == "Starting"
                    || restoring_torch
                    || (self.s.status.state == "Run"
                        || self.s.status.state == "Hold:1"
                        || self.s.status.state == "Idle" && self.s.status.file.is_some())
                        && !matches!(self.pause, PauseState::Paused { .. }))
            {
                self.tracker.elapsed += dt;
                if restoring_torch {
                    self.tracker.restore_time += dt;
                }
            }
            loop {
                match self.rx.try_recv() {
                    Ok(action) => {
                        if let Err(e) = self.action(action) {
                            self.fail(format!("{e:#}"));
                        }
                    }
                    Err(mpsc::TryRecvError::Empty) => break,
                    Err(mpsc::TryRecvError::Disconnected) => {
                        if shutdown.is_none() {
                            shutdown = Some(Instant::now());
                            if self.s.probing {
                                let _ = self.action(Action::Stop);
                            } else if self.trace.is_some() {
                                let _ = self.action(Action::CancelTrace);
                            } else {
                                let _ = self.action(Action::CancelJog);
                            }
                        }
                        break;
                    }
                }
            }
            if self.link.is_none() && now >= self.reconnect {
                self.reconnect = now + Duration::from_secs(2);
                match Link::connect(&self.address) {
                    Ok(link) => {
                        self.s.peer_ip = link.peer_ip();
                        self.link = Some(link);
                        self.s.jog_override_supported = None;
                        self.jog_probe_after = Instant::now();
                        if self.jog_override.is_some() {
                            // Discard abandoned opted-in jogs before restoring
                            // the shared register. Jog cancel ignores jobs.
                            let _ = self.realtime(&[protocol::JOG_CANCEL]);
                        }
                        if self.cancel_trace_on_connect {
                            let _ = self.realtime(&[protocol::HOLD]);
                            self.stopping = Some(Instant::now());
                            self.cancel_trace_on_connect = false;
                        }
                        self.s.connected = true;
                        self.s.tracing = self.trace_restore.is_some();
                        self.s.status = Status::default();
                        self.s.status.state = "Connecting".into();
                        self.s.modal.clear();
                        self.s.initialized = false;
                        self.s.acceleration = [None; 2];
                        self.s.z_acceleration = None;
                        self.s.planner_blocks = None;
                        self.jog_ack_delay = 0.01;
                        self.got_units = false;
                        self.init_started = false;
                        self.selected_work_system = false;
                        self.coordinate_recovery = if self.jog_override.is_some() {
                            // An interrupted jog may have moved after its last
                            // checkpoint. Its live work coordinates win.
                            CoordinateRecovery::Ready
                        } else {
                            CoordinateRecovery::Pending
                        };
                        self.queue.clear();
                        self.pending = None;
                        self.queue.push_back("$report_inches".into());
                        self.queue.push_back("$Report/Interval=100".into());
                        self.queue.push_back("$I".into());
                        self.need_verify = self.s.program.is_some() && !self.need_upload;
                        self.preview_dirty = true;
                        self.s.log(format!("Connected to {}", self.address));
                    }
                    Err(_) => {
                        self.s.phase = "Reconnecting…".into();
                    }
                }
            }
            if let Err(e) = self.network() {
                self.disconnected(format!("{e:#}"));
            }
            if let Err(e) = self.console_network() {
                self.console_link = None;
                self.console_pending.clear();
                self.fail(format!(
                    "Console connection lost; commands will not be repeated: {e:#}"
                ));
            }
            if let Err(e) = self.advance_pause() {
                self.fail(format!("{e:#}"));
            }
            if let Err(e) = self.advance_stop() {
                self.fail(format!("{e:#}"));
            }
            if let Err(e) = self.advance_jog_restart() {
                self.fail(format!("{e:#}"));
            }
            if let Err(e) = self.advance_trace_restore() {
                self.fail(format!("{e:#}"));
            }
            if let Err(e) = self.advance_trace() {
                self.fail(format!("{e:#}"));
            }
            if let Err(e) = self.advance_jog() {
                self.fail(format!("{e:#}"));
            }
            if let Err(e) = self.advance_jog_override() {
                self.fail(format!("{e:#}"));
            }
            if let Err(e) = self.advance_feed_override() {
                self.fail(format!("{e:#}"));
            }
            self.advance_jog_probe();
            self.s.jog_detecting = self
                .pending
                .as_ref()
                .is_some_and(|(cmd, _)| *cmd == jog_override::PROBE)
                || self.queue.iter().any(|cmd| *cmd == jog_override::PROBE);
            if let Err(error) = self.advance_probe() {
                let _ = self.abort_probe();
                self.fail(format!("{error:#}"));
            }
            self.restore_uncompensated();
            self.advance_transfer();
            self.checkpoint_coordinates();
            self.s.elapsed = self.tracker.elapsed;
            if !self.s.timing_uncertain {
                self.s.coefficient = self.tracker.coefficient();
            }
            if let Some(p) = &self.s.program {
                self.s.remaining = p.total.minus(self.tracker.completed).seconds(
                    self.s.status.feed_override,
                    self.s.status.rapid_override,
                    self.s.coefficient,
                );
            }
            if shutdown.is_some_and(|at| {
                self.trace_restore.is_none()
                    && self.stopping.is_none()
                    && self.jog_override.is_none()
                    || self.link.is_none()
                    || at.elapsed() > Duration::from_secs(8)
            }) {
                self.checkpoint_coordinates();
                if let Err(e) = self.coordinates.flush() {
                    eprintln!("Cannot save coordinates: {e:#}");
                }
                return;
            }
            *self.shared.lock().unwrap() = self.s.clone();
            thread::sleep(Duration::from_millis(10));
        }
    }
    fn fail(&mut self, message: String) {
        self.s.log(format!("Error: {message}"));
        self.s.error = Some(message);
    }
    fn disconnected(&mut self, message: String) {
        self.s.probe_reference = false;
        if self.s.probing {
            let _ = self.abort_probe();
            self.fail(
                "Contour probing interrupted by connection loss; cutting was not started".into(),
            );
        }
        if let Some(lease) = &mut self.jog_override {
            lease.interrupt();
            let _ = self.realtime(&[protocol::JOG_CANCEL]);
        }
        if self.s.connected && self.s.job {
            self.lost_at = Some((Instant::now(), self.s.status.state == "Run"));
        }
        if self.trace_restore.is_some() {
            self.trace = None;
            if let Some(restore) = &mut self.trace_restore {
                restore.phase = RestorePhase::WaitingReset;
                restore.outcome = "Hull trace cancelled by disconnection".into();
            }
            let _ = self.realtime(&[protocol::HOLD]);
            self.cancel_trace_on_connect = true;
            self.s
                .log("Hull trace cancelled by disconnection; it will not restart");
        }
        self.link = None;
        self.console_link = None;
        self.console_pending.clear();
        self.s.connected = false;
        self.s.initialized = false;
        self.s.ready = false;
        self.s.status.state = "Disconnected".into();
        self.s.phase = "Reconnecting…".into();
        self.pending_program_pause = None;
        self.s.pause_message = None;
        self.manual_job_hold = false;
        self.s.log(message);
        self.s.files.clear();
        self.queue.clear();
        self.pending = None;
        self.jog = None;
        self.trace = None;
        self.jog_restart = None;
        self.s.jog_restarting = false;
        self.s.tracing = false;
        self.stopping = None;
        self.auto_reports = false;
        self.s.status.at = None;
        self.s.feed_override_pending = self.user_feed.is_some();
        self.feed_restore_sent = None;
        self.reset_wait = None;
        if self.s.job {
            self.s.timing_uncertain = true;
            self.reconcile_job = true;
        }
        // Never replay a torch toggle, cycle-start, jog or queued manual coordinate edit.
        // Coordinate recovery uses only the last acknowledged/reported position.
        self.pause = match self.pause {
            PauseState::TurningOff { was_lit, .. } | PauseState::Paused { was_lit } => {
                PauseState::Paused { was_lit }
            }
            PauseState::Restoring { .. } => PauseState::Paused { was_lit: true },
            other => other,
        };
        self.reconcile_pause = !matches!(self.pause, PauseState::None);
    }
    fn realtime(&mut self, bytes: &[u8]) -> Result<()> {
        self.link.as_mut().context_link()?.send(bytes)?;
        for &byte in bytes {
            if byte != b'?' {
                self.s.console(match byte {
                    protocol::HOLD => "> ! (feed hold)".into(),
                    protocol::RESUME => "> ~ (cycle start)".into(),
                    protocol::RESET => "> 0x18 (soft reset)".into(),
                    protocol::JOG_CANCEL => "> 0x85 (cancel jog)".into(),
                    protocol::TORCH_TOGGLE => "> 0x9e (torch override)".into(),
                    _ => format!("> 0x{byte:02x} (realtime override)"),
                });
            }
        }
        Ok(())
    }
    fn network(&mut self) -> Result<()> {
        let Some(link) = &mut self.link else {
            return Ok(());
        };
        let establishing_position =
            !self.s.initialized || !self.s.status.position_known || !self.s.status.wco_known;
        if self.poll.elapsed()
            > Duration::from_millis(if self.auto_reports && !establishing_position {
                1000
            } else {
                100
            })
        {
            link.send(b"?")?;
            self.poll = Instant::now();
        }
        let lines = link.poll()?;
        for line in lines {
            self.line(&line)?;
        }
        if self
            .reset_wait
            .is_some_and(|t| t.elapsed() > Duration::from_secs(3))
        {
            anyhow::bail!("Reset handshake timed out");
        }
        if self
            .s
            .status
            .at
            .is_some_and(|t| t.elapsed() > Duration::from_secs(4))
        {
            anyhow::bail!("Controller status timed out");
        }
        if self.s.status.at.is_none()
            && self
                .pending
                .as_ref()
                .is_some_and(|(_, t)| t.elapsed() > Duration::from_secs(4))
        {
            anyhow::bail!("Controller handshake timed out");
        }
        if self.pending.as_ref().is_some_and(|(cmd, t)| {
            !(cmd.trace && self.trace.is_some())
                && !cmd.starts_with("$LocalFS/Run=")
                && !self.s.probing
                && self.stopping.is_none()
                && t.elapsed() > Duration::from_secs(5)
        }) {
            anyhow::bail!("Controller command timed out; it will not be repeated");
        }
        if self.pending.is_none() {
            if let Some(command) = self.queue.pop_front() {
                // An offset-change auto report can arrive before the command's ok.
                // Invalidate before sending so that report remains usable.
                if command.starts_with("G10") || command == "G54" || command == "G21G54" {
                    self.s.status.wco_known = false;
                    self.s.status.position_known = false;
                }
                self.link.as_mut().unwrap().command(&command)?;
                self.s.console(format!("> {command}"));
                self.pending = Some((command, Instant::now()));
            } else if self.init_started && self.got_units && self.s.status.fresh() {
                if !self.selected_work_system && self.s.status.idle() && !self.s.job {
                    self.selected_work_system = true;
                    self.queue.push_back("G54".into());
                    self.queue.push_back("$Report/Interval=100".into());
                    self.queue.push_back("$G".into());
                    self.s.status.wco_known = false;
                    self.s.status.position_known = false;
                } else if self.recover_coordinates()? {
                    self.s.initialized = true;
                }
                if !self.s.job && self.s.phase == "Reconnecting…" {
                    self.s.phase.clear();
                }
            }
        }
        Ok(())
    }
    fn console_connection(&mut self) -> Result<&mut Link> {
        if self.console_link.is_none() {
            self.console_link = Some(Link::connect(&self.address).context("Connect console")?);
        }
        Ok(self.console_link.as_mut().unwrap())
    }
    fn console_command(&mut self, command: &str) -> Result<()> {
        self.console_connection()?.command(command)?;
        self.s.console(format!("> {command}"));
        self.console_pending.push_back(command.into());
        if command.starts_with("G10") || command == "G54" || command == "G21G54" {
            self.s.status.wco_known = false;
            self.s.status.position_known = false;
        }
        Ok(())
    }
    fn console_realtime(&mut self, byte: u8) -> Result<()> {
        if self.link.is_some() {
            self.realtime(&[byte])
        } else {
            self.console_connection()?.send(&[byte])?;
            if byte != b'?' {
                self.s.console(format!("> {} (realtime)", char::from(byte)));
            }
            Ok(())
        }
    }
    fn console_network(&mut self) -> Result<()> {
        let Some(link) = &mut self.console_link else {
            return Ok(());
        };
        for line in link.poll()? {
            // The new channel has its own welcome banner and acknowledgements.
            // Neither may reset the main channel or complete its pending job.
            if line.starts_with("[GC:") {
                self.line(&line)?;
            } else {
                self.s.console(&line);
            }
            if (line == "ok" || line.starts_with("error:"))
                && let Some(command) = self.console_pending.pop_front()
            {
                if line.starts_with("error:") {
                    self.fail(format!("{command}: {line}"));
                }
                self.preview_dirty = true;
                if self.link.is_some() {
                    // An unchanged G10/G54 need not emit a changed-WCO report.
                    // Refresh all status fields explicitly rather than waiting
                    // for the sparse WCO counter while motion stays disabled.
                    if (command.starts_with("G10")
                        || command == "G54"
                        || command == "G21G54"
                        || !self.s.status.wco_known)
                        && !self.queue.iter().any(|cmd| *cmd == "$Report/Interval=100")
                    {
                        self.queue.push_front("$Report/Interval=100".into());
                    }
                    self.realtime(b"?")?;
                }
            }
        }
        Ok(())
    }
    fn coordinate_tolerance(&self) -> f64 {
        // Report/Inches has a coarser effective resolution after conversion to mm.
        if self.inches { 0.004 } else { 0.001 }
    }
    fn recover_coordinates(&mut self) -> Result<bool> {
        match self.coordinate_recovery {
            CoordinateRecovery::Ready => return Ok(true),
            CoordinateRecovery::Failed => return Ok(false),
            CoordinateRecovery::Writing => {
                // Keep the WCO reported since the offset write. FluidNC sends it
                // on change, then omits it from most Idle reports. Only request
                // a fresh position after all writes have been acknowledged.
                self.s.status.position_known = false;
                self.coordinate_recovery = CoordinateRecovery::Verifying(Instant::now());
                self.realtime(b"?")?;
                return Ok(false);
            }
            CoordinateRecovery::Verifying(started) => {
                if self.s.status.at.is_some_and(|at| at > started)
                    && self.s.status.fresh()
                    && self.s.status.position_known
                    && self.s.status.wco_known
                {
                    let target = self.coordinates.get(&self.address).unwrap();
                    if self.s.status.wpos.distance(target) <= self.coordinate_tolerance() {
                        self.coordinate_recovery = CoordinateRecovery::Ready;
                        self.s.phase.clear();
                        self.s
                            .log("Work coordinates restored; toolhead assumed unmoved");
                        return Ok(true);
                    }
                    // Missing/delayed reports are a transport problem, not proof
                    // that G10 failed. Let the heartbeat reconnect on an outage;
                    // only reject restoration when fresh coordinates disagree.
                    if started.elapsed() > Duration::from_secs(3) {
                        self.coordinate_recovery = CoordinateRecovery::Failed;
                        self.s.phase = "Coordinate restoration failed".into();
                        let actual = self.s.status.wpos;
                        self.fail(format!(
                            "Coordinate restoration mismatch: expected ({:.6}, {:.6}, {:.6}), reported ({:.6}, {:.6}, {:.6}) mm; reconnect to retry",
                            target.x, target.y, target.z, actual.x, actual.y, actual.z
                        ));
                    }
                }
                return Ok(false);
            }
            CoordinateRecovery::Pending => {}
        }
        // A live job/jog can move during an outage. Its coordinates remain authoritative;
        // do not defer a stale restoration until the motion finishes.
        if self.s.status.state == "Run"
            || self.s.status.state == "Jog"
            || self.s.status.state.starts_with("Hold")
            || self.s.status.file.is_some()
        {
            self.coordinate_recovery = CoordinateRecovery::Ready;
            self.s
                .log("Controller is active; keeping its live work coordinates");
            return Ok(true);
        }
        let Some(target) = self.coordinates.get(&self.address) else {
            self.coordinate_recovery = CoordinateRecovery::Ready;
            return Ok(true);
        };
        // Unlock is available while waiting in Alarm. No automatic unlock or motion.
        if !self.selected_work_system
            || !self.s.status.idle()
            || !self.s.status.position_known
            || !self.s.status.wco_known
            || self.s.status.accessory_at.is_none()
            || self.s.status.torch
        {
            return Ok(false);
        }
        if self.s.status.wpos.distance(target) <= self.coordinate_tolerance() {
            self.coordinate_recovery = CoordinateRecovery::Ready;
            return Ok(true);
        }
        self.s.initialized = false;
        self.s.phase = "Restoring work coordinates…".into();
        self.coordinate_recovery = CoordinateRecovery::Writing;
        self.queue.push_back("G21".into());
        self.queue
            .push_back(format!("G10L20P1X{:.6}Y{:.6}Z{:.6}", target.x, target.y, target.z).into());
        if !self.s.options.initial_mm {
            self.queue.push_back("G20".into());
        }
        self.queue.push_back("$Report/Interval=100".into());
        self.queue.push_back("$G".into());
        self.preview_dirty = true;
        Ok(false)
    }
    fn checkpoint_coordinates(&mut self) {
        let can_checkpoint = self.s.connected
            && self.s.initialized
            && matches!(self.coordinate_recovery, CoordinateRecovery::Ready)
            && self.s.status.fresh()
            && self.s.status.position_known
            && self.s.status.wco_known
            && self
                .pending
                .as_ref()
                .is_none_or(|(cmd, _)| cmd.starts_with("$LocalFS/Run=") || cmd.starts_with("$J="))
            && self.queue.iter().all(|cmd| *cmd == jog_override::PROBE);
        if !can_checkpoint {
            return;
        }
        if let Err(e) = self.coordinates.record(&self.address, self.s.status.wpos)
            && !self.checkpoint_error
        {
            self.fail(format!(
                "Cannot save coordinates across app restarts: {e:#}"
            ));
            self.checkpoint_error = true;
        }
    }
    fn line(&mut self, line: &str) -> Result<()> {
        self.s.console(line);
        if let Some(cycle) = self.probe.as_mut()
            && cycle.stage == Stage::Origin
            && let Some(wait) = cycle.wait.as_mut()
            && let Some(point) = protocol::reported_g54(line, self.inches)
        {
            wait.origin = Some(point);
            return Ok(());
        }
        if let Some(cycle) = self.probe.as_mut()
            && cycle.stage == Stage::Touch
            && let Some(wait) = cycle.wait.as_mut()
            && let Some(result) = protocol::probe_result(line, self.inches)
        {
            match result {
                Ok(point) => wait.trigger = Some(point),
                Err(error) => {
                    let _ = self.abort_probe();
                    self.fail(format!("{error:#}"));
                }
            }
            return Ok(());
        }
        if self.s.job
            && self.stopping.is_none()
            && let Some(n) = line
                .strip_prefix("[MSG:INFO: MSG,")
                .and_then(|text| text.strip_prefix(gcode::PAUSE_MARKER))
                .and_then(|text| text.strip_suffix(']'))
                .and_then(|text| text.parse::<usize>().ok())
            && let Some(index) = n.checked_sub(1)
            && self
                .s
                .program
                .as_ref()
                .and_then(|p| p.blocks.get(index))
                .is_some_and(|block| block.program_pause)
        {
            self.pending_program_pause = Some(index);
        }
        if line.starts_with('<') {
            // Status positions cannot be interpreted until Report/Inches is known.
            if !self.got_units {
                return Ok(());
            }
            let previous_state = self.s.status.state.clone();
            self.s.status.update(line, self.inches);
            if line.contains("|Ov:") {
                let feed = self.user_feed.get_or_insert_with(|| {
                    self.jog_override
                        .as_ref()
                        .map(|lease| lease.saved)
                        .or_else(|| {
                            self.trace_restore
                                .as_ref()
                                .map(|restore| restore.saved.feed)
                        })
                        .unwrap_or((self.s.status.feed_override * 100.0).round() as u8)
                });
                if self.jog_override.is_none()
                    && self.trace_restore.is_none()
                    && (self.s.status.feed_override * 100.0 - f64::from(*feed)).abs() >= 0.5
                {
                    self.s.feed_override_pending = true;
                }
            }
            if !self.s.status.state.contains("Alarm") {
                self.s.alarm = None;
            }
            if self.reconcile_job && self.s.status.at.is_some() {
                if let Some((lost, was_running)) = self.lost_at.take()
                    && was_running
                    && self.s.status.state == "Run"
                {
                    self.tracker.elapsed += lost.elapsed().as_secs_f64();
                }
                if self.s.status.idle() {
                    self.reconcile_job = false;
                    self.s.job = false;
                    self.pause = PauseState::None;
                    self.s.phase = "Job ended while disconnected".into();
                    self.need_verify = self.s.program.is_some();
                    self.reconcile_pause = false;
                }
            }
            if self.reconcile_pause && self.s.status.accessory_at.is_some() {
                self.reconcile_pause = false;
                if self.s.status.held() {
                    let remembered = match self.pause {
                        PauseState::Paused { was_lit } => was_lit,
                        _ => self.s.status.torch,
                    };
                    if self.s.status.torch {
                        self.realtime(&[protocol::TORCH_TOGGLE])?;
                        self.pause = PauseState::TurningOff {
                            was_lit: remembered,
                            sent: Instant::now(),
                        };
                    } else {
                        self.pause = PauseState::Paused {
                            was_lit: remembered,
                        };
                        self.s.phase = "Paused · torch off".into();
                    }
                } else if self.s.status.state == "Run" {
                    self.pause = PauseState::None;
                }
            }
            // A job may finish before the first post-Run poll. Its deferred ack
            // is authoritative; do not infer completion from a stale Idle sample.
            if self.s.status.position_known {
                self.s.options.start = self.s.status.wpos;
                self.s.options.wco = self.s.status.wco;
            }
            let holding = self.s.status.state.starts_with("Hold");
            let was_holding = previous_state.starts_with("Hold");
            if !holding {
                self.s.pause_message = None;
                if was_holding {
                    self.manual_job_hold = false;
                }
            }
            // The marker can arrive before motion stops. A new marker also
            // identifies a second M0 even if polling never saw Run between holds.
            let marked_pause = !self.manual_job_hold && self.pending_program_pause.is_some();
            if holding
                && !self.s.probing
                && matches!(self.pause, PauseState::None)
                && self.s.job
                && self.stopping.is_none()
                && (!was_holding || marked_pause)
            {
                self.pause = PauseState::Holding;
                if marked_pause {
                    self.s.pause_message = self.pending_program_pause.take();
                }
            }
            if self.s.job && !self.s.probing {
                if let Some(p) = &self.s.program {
                    let (active, progress) = self.tracker.sample(p, &self.s.status);
                    if active.is_some() {
                        self.s.active = active;
                    }
                    self.s.progress = progress;
                }
                if self.s.status.file.as_ref().is_some_and(|f| {
                    let expected = if self.uncompensated.is_some() {
                        probe::FILE
                    } else {
                        "plasma.nc"
                    };
                    f.rsplit('/').next() != Some(expected)
                }) {
                    self.s.timing_uncertain = true;
                    self.fail(
                        "A different controller file is running; local line mapping is unavailable"
                            .into(),
                    );
                }
            }
            return Ok(());
        }
        if line.starts_with("Grbl ")
            && (self.s.initialized
                || self.reset_wait.is_some()
                || self.init_started
                || self.got_units)
        {
            self.s.probe_reference = false;
            if self.s.probing {
                self.clear_probe();
                self.fail("Controller reset during probing; cutting was not started".into());
            }
            self.s.jog_override_supported = None;
            self.s.feed_override_pending = self.user_feed.is_some();
            self.feed_restore_sent = None;
            self.jog_probe_after = Instant::now();
            if let Some(lease) = &mut self.jog_override {
                lease.interrupt();
            }
            self.trace = None;
            if let Some(restore) = &mut self.trace_restore {
                if matches!(restore.phase, RestorePhase::Tracing) {
                    restore.outcome = "Hull trace interrupted by controller reset".into();
                }
                restore.phase = RestorePhase::WaitingIdle;
            }
            self.jog = None;
            self.jog_restart = None;
            self.s.jog_restarting = false;
            self.s.tracing = self.trace_restore.is_some();
            self.stopping = None;
            self.reset_wait = None;
            self.s.ready = false;
            self.s.job = false;
            self.pause = PauseState::None;
            self.queue.clear();
            self.pending = None;
            self.console_link = None;
            self.console_pending.clear();
            self.s.initialized = false;
            self.init_started = false;
            self.s.acceleration = [None; 2];
            self.s.z_acceleration = None;
            self.s.planner_blocks = None;
            self.jog_ack_delay = 0.01;
            self.selected_work_system = false;
            // A banner on an existing connection refreshes protocol state, not
            // the work origin. Only an unfinished connection setup may still
            // need its initial coordinate restoration.
            if !matches!(self.coordinate_recovery, CoordinateRecovery::Ready) {
                self.coordinate_recovery = CoordinateRecovery::Pending;
            }
            self.s.status = Status::default();
            self.s.status.state = "Connecting".into();
            self.s.modal.clear();
            self.got_units = false;
            self.auto_reports = false;
            self.queue.push_back("$report_inches".into());
            self.queue.push_back("$Report/Interval=100".into());
            self.queue.push_back("$I".into());
            self.need_verify = self.s.program.is_some();
        }
        if line.contains("FluidNC") {
            self.s.version = line.into();
        }
        if let Some(value) = line.strip_prefix("$13=") {
            self.inches = value.trim() == "1";
            self.got_units = true;
        }
        if let Some(value) = line.strip_prefix("$/report_inches=") {
            self.inches = value.trim() == "true";
            self.got_units = true;
        }
        if let Some(value) = line.strip_prefix("$/use_line_numbers=") {
            self.s.line_numbers = value.trim() == "true";
        }
        for (axis, key) in [
            "$/axes/x/acceleration_mm_per_sec2=",
            "$/axes/y/acceleration_mm_per_sec2=",
            "$/axes/z/acceleration_mm_per_sec2=",
        ]
        .into_iter()
        .enumerate()
        {
            if let Some(value) = line
                .strip_prefix(key)
                .and_then(|v| v.parse::<f64>().ok())
                .filter(|v| v.is_finite() && *v > 0.0)
            {
                if axis == 2 {
                    self.s.z_acceleration = Some(value);
                } else {
                    self.s.acceleration[axis] = Some(value);
                }
            }
        }
        if let Some(blocks) = line
            .strip_prefix("$/planner_blocks=")
            .and_then(|v| v.parse::<usize>().ok())
            .filter(|v| (10..=120).contains(v))
        {
            self.s.planner_blocks = Some(blocks);
        }
        for (axis, key) in [
            ('x', "$/axes/x/max_rate_mm_per_min="),
            ('y', "$/axes/y/max_rate_mm_per_min="),
            ('z', "$/axes/z/max_rate_mm_per_min="),
        ] {
            if let Some(v) = line
                .strip_prefix(key)
                .and_then(|v| v.parse::<f64>().ok())
                .filter(|v| v.is_finite() && *v > 0.0)
            {
                match axis {
                    'x' => self.s.options.rapid.x = v,
                    'y' => self.s.options.rapid.y = v,
                    _ => self.s.options.rapid.z = v,
                }
            }
        }
        if let Some(modal) = line.strip_prefix("[GC:").and_then(|s| s.strip_suffix(']')) {
            self.s.modal = modal.into();
            for word in modal.split_whitespace() {
                match word {
                    "G20" => self.s.options.initial_mm = false,
                    "G21" => self.s.options.initial_mm = true,
                    "G90" => self.s.options.initial_absolute = true,
                    "G91" => self.s.options.initial_absolute = false,
                    "G0" => self.s.options.initial_motion = 0,
                    "G1" => self.s.options.initial_motion = 1,
                    "G2" => self.s.options.initial_motion = 2,
                    "G3" => self.s.options.initial_motion = 3,
                    "M3" => self.s.options.initial_spindle = true,
                    "M5" => self.s.options.initial_spindle = false,
                    "G17" => self.s.options.initial_xy_plane = true,
                    "G18" | "G19" => self.s.options.initial_xy_plane = false,
                    "G94" => self.s.options.initial_feed_per_minute = true,
                    "G93" => self.s.options.initial_feed_per_minute = false,
                    _ => {}
                }
                if let Some(f) = word.strip_prefix('F').and_then(|s| s.parse::<f64>().ok()) {
                    // FluidNC 4.1.1 reports its internal mm/min feed in $G,
                    // even when the modal units are G20 (Report.cpp).
                    self.s.options.initial_feed = f;
                }
            }
            self.s.options.initial_speed = modal
                .split_whitespace()
                .find_map(|w| w.strip_prefix('S')?.parse().ok())
                .unwrap_or(0.0);
        }
        if (line == "ok" || line.starts_with("error:"))
            && let Some((cmd, sent)) = self.pending.take()
        {
            if let Some(wait) = self.probe.as_mut().and_then(|cycle| cycle.wait.as_mut()) {
                if line == "ok" {
                    wait.ack = Some(Instant::now());
                    self.realtime(b"?")?;
                    self.poll = Instant::now();
                } else {
                    let _ = self.abort_probe();
                    self.fail(format!("Probe command {cmd} failed: {line}"));
                }
                return Ok(());
            }
            if cmd == jog_override::PROBE {
                match line {
                    "ok" => {
                        self.s.jog_override_supported = Some(true);
                        if let Some(jog) = &mut self.jog {
                            let base = jog.speed / if jog.boosted { 4.0 } else { 1.0 };
                            jog.use_override = true;
                            jog.set_speed(base, jog.boosted);
                        }
                        self.s.log("Jog feed override supported");
                    }
                    "error:36" => {
                        self.s.jog_override_supported = Some(false);
                        self.s
                            .log("Jog feed override unavailable; using ordinary jog feeds");
                    }
                    _ => {
                        // Busy/alarm errors say nothing about P support.
                        self.jog_probe_after = Instant::now() + Duration::from_secs(1);
                    }
                }
                self.realtime(b"?")?;
                self.poll = Instant::now();
                return Ok(());
            }
            if cmd.starts_with("$J=") && line == "ok" {
                if self.jog_restart.is_none() {
                    self.jog_ack_delay =
                        (self.jog_ack_delay * 0.9).max(sent.elapsed().as_secs_f64());
                }

                if let Some(jog) = &mut self.jog {
                    jog.sent_at = Some(Instant::now());
                }
            }
            if cmd.trace
                && line == "ok"
                && let Some(trace) = &mut self.trace
            {
                trace.sent = Some(Instant::now());
            }
            if line.starts_with("error:") {
                if cmd.trace && self.trace.is_none() && self.trace_restore.is_some() {
                    self.fail_trace_restore(format!("{cmd}: {line}"));
                } else {
                    self.fail(format!("{cmd}: {line}"));
                }
                if cmd.trace && self.trace.is_some() {
                    self.action(Action::Stop)?;
                }
                if matches!(self.coordinate_recovery, CoordinateRecovery::Writing)
                    || (!self.s.initialized && cmd == "G54")
                {
                    self.coordinate_recovery = CoordinateRecovery::Failed;
                    self.s.phase = "Coordinate restoration failed".into();
                    self.queue.clear();
                    self.s.initialized = false;
                }
                if cmd.starts_with("$LocalFS/Run=") {
                    self.realtime(&[protocol::RESET])?;
                    self.s.job = false;
                }
                if cmd.starts_with("$J=") {
                    self.jog = None;
                    self.jog_restart = None;
                    self.s.jog_restarting = false;
                }
                if cmd.starts_with("G10") {
                    self.s.status.position_known = false;
                }
            } else if cmd.starts_with("$LocalFS/Run=") {
                self.finish();
            }
            if line == "ok" {
                if cmd == "$Report/Interval=100" {
                    self.auto_reports = true;
                }
                // Refresh promptly after any acknowledged write, rather than waiting
                // for the ordinary heartbeat. Auto reports also force changed WCO/Ov fields.
                self.realtime(b"?")?;
                self.poll = Instant::now();
            }
            if cmd == "$I" && !self.init_started {
                self.init_started = true;
                for cmd in [
                    "$G",
                    "$use_line_numbers",
                    "$axes/x/max_rate_mm_per_min",
                    "$axes/y/max_rate_mm_per_min",
                    "$axes/z/max_rate_mm_per_min",
                    "$axes/x/acceleration_mm_per_sec2",
                    "$axes/y/acceleration_mm_per_sec2",
                    "$axes/z/acceleration_mm_per_sec2",
                    "$planner_blocks",
                ] {
                    self.queue.push_back(cmd.into());
                }
            }
        }
        if line.starts_with("ALARM:") {
            if self.s.probing {
                self.clear_probe();
                self.pending = None;
                self.fail(format!("Contour probing interrupted: {line}"));
            }
            self.s.probe_reference = false;
            if self.pending.as_ref().is_some_and(|(cmd, _)| {
                cmd.starts_with("$LocalFS/Run=") || cmd.starts_with("$J=") || cmd.trace
            }) {
                self.pending = None;
            }
            self.trace = None;
            if let Some(restore) = &mut self.trace_restore {
                restore.phase = RestorePhase::WaitingIdle;
                restore.outcome = "Hull trace stopped by alarm".into();
            }
            self.jog = None;
            self.jog_restart = None;
            self.s.jog_restarting = false;
            self.s.tracing = self.trace_restore.is_some();
            self.queue
                .retain(|cmd| !cmd.starts_with("$J=") && !cmd.trace);
            self.s.alarm = Some(line.into());
            self.s.status.state = "Alarm".into();
            self.s.job = false;
            self.pause = PauseState::None;
        }
        Ok(())
    }
    fn finish(&mut self) {
        self.s.job = false;
        // M2/M30 can acknowledge the file before the reset Ov report arrives.
        // Require a new override report before allowing another Run.
        self.s.status.override_at = None;
        self.s.feed_override_pending = self.user_feed.is_some();
        self.feed_restore_sent = None;
        self.pause = PauseState::None;
        self.s.phase = "Completed".into();
        self.s.progress = 1.0;
        if let Some(p) = &self.s.program {
            self.tracker.completed = p.total;
        }
        self.s.log("Job completed");
        self.queue.push_back("$G".into());
    }
    fn set_work_coordinates(&mut self, words: String) -> Result<()> {
        ensure!(
            self.s.connected
                && self.s.initialized
                && self.s.status.fresh()
                && self.s.status.idle()
                && !self.s.job
                && !self.s.tracing
                && self.jog.is_none(),
            "Coordinates can only be changed while idle"
        );
        ensure!(!self.s.jog_restarting, "Wait for the jog restart to finish");
        ensure!(
            !self.s.transferring,
            "Wait for upload verification before changing coordinates"
        );
        self.s.probe_points = Arc::default();
        // Assign work coordinates at the current physical position, in mm.
        // Both XY words go into one G10 when selecting a point in the preview.
        self.queue.push_back("G21G54".into());
        self.queue.push_back(format!("G10L20P1{words}").into());
        self.queue.push_back("$Report/Interval=100".into());
        self.queue.push_back("$G".into());
        self.s.status.wco_known = false;
        self.s.status.position_known = false;
        self.preview_dirty = true;
        Ok(())
    }
    fn start_cut(&mut self, filename: &str) -> Result<()> {
        self.realtime(&[0x99])?; // A relay must not inherit an old spindle-speed override.
        self.queue
            .push_back(format!("$LocalFS/Run={filename}").into());
        self.s.job = true;
        self.s.phase = "Starting".into();
        self.pending_program_pause = None;
        self.s.pause_message = None;
        self.manual_job_hold = false;
        self.s.error = None;
        self.tracker = Tracker {
            last_feed: self.s.status.feed_override,
            last_rapid: self.s.status.rapid_override,
            ..Default::default()
        };
        self.s.active = None;
        self.s.progress = 0.0;
        self.s.timing_uncertain = false;
        self.pause = PauseState::None;
        Ok(())
    }

    fn start_probe(&mut self) -> Result<()> {
        let limits = self.probe_settings.limits()?;
        ensure!(
            self.s.probe_reference && self.s.status.position_has_z,
            "Establish the machine Z reference and confirm it beside Probe contours"
        );
        ensure!(
            self.s.modal.split_whitespace().any(|word| word == "G54"),
            "Select G54 before contour probing"
        );
        ensure!(
            !self.s.status.probe_active,
            "Release the probe before starting"
        );
        ensure!(
            limits.feed <= self.s.options.rapid.z,
            "Probe feed exceeds the Z axis rate"
        );
        ensure!(
            self.s.status.mpos.z >= limits.lower_z - probe::POSITION_EPSILON
                && self.s.status.mpos.z <= limits.travel_z + probe::POSITION_EPSILON,
            "Current Z is outside the configured probing Z range"
        );
        let plan = probe::Plan::new(self.s.program.as_ref().unwrap())?;
        self.probe = Some(Cycle {
            plan,
            limits,
            wco: self.s.status.wco,
            heights: Vec::new(),
            stage: Stage::Origin,
            wait: None,
        });
        self.s.job = true;
        self.s.probing = true;
        self.s.error = None;
        self.s.phase = "Preparing contour probing".into();
        self.s.active = None;
        self.s.progress = 0.0;
        self.s.probe_points = Arc::default();
        self.tracker = Tracker {
            last_feed: 1.0,
            last_rapid: 1.0,
            ..Default::default()
        };
        Ok(())
    }

    fn clear_probe(&mut self) {
        self.probe = None;
        self.compensated = None;
        self.s.probing = false;
        self.s.job = false;
        self.s.phase = "Contour probing stopped".into();
    }

    fn abort_probe(&mut self) -> Result<()> {
        let moving = self
            .probe
            .as_ref()
            .is_some_and(|cycle| cycle.wait.is_some());
        self.clear_probe();
        if moving && self.link.is_some() {
            self.reset_controller()?;
            self.s.phase = "Contour probing stopped".into();
        }
        Ok(())
    }

    fn stop_probe(&mut self) -> Result<()> {
        let moving = self.probe.as_ref().is_some_and(|cycle| {
            matches!(cycle.stage, Stage::Raise | Stage::Travel | Stage::Touch)
                && cycle.wait.is_some()
        });
        self.clear_probe();
        self.pending = None;
        if moving {
            // Reuse the ordinary hold-then-reset sequence for an operator stop.
            // Keep motion controls blocked until that sequence finishes.
            self.s.job = true;
            if let Err(error) = self.action(Action::Stop) {
                let _ = self.reset_controller();
                return Err(error);
            }
        }
        Ok(())
    }

    fn restore_uncompensated(&mut self) {
        if !self.s.job
            && let Some(program) = self.uncompensated.take()
        {
            self.s.program = Some(program);
            self.preview_dirty = true;
        }
    }

    fn advance_probe(&mut self) -> Result<()> {
        let Some(cycle) = self.probe.as_mut() else {
            return Ok(());
        };
        let status = &self.s.status;
        ensure!(
            self.s.connected && self.s.initialized && self.s.probe_reference,
            "Z reference or connection lost during probing"
        );
        if !status.fresh() {
            return Ok(());
        }
        ensure!(
            status.position_has_z
                && status.position_known
                && status.wco_known
                && status.wco.distance(cycle.wco) <= probe::POSITION_EPSILON,
            "The work origin or position changed during probing"
        );
        ensure!(
            !status.torch
                && status.file.is_none()
                && matches!(status.state.as_str(), "Idle" | "Run"),
            "Controller left the probing state ({})",
            status.state
        );
        let position = status.mpos;
        let limits = cycle.limits;
        if let Some(wait) = &cycle.wait {
            ensure!(
                wait.sent.elapsed() < wait.timeout,
                "Timed out waiting for the contour probe move"
            );
            let Some(ack) = wait.ack else {
                return Ok(());
            };
            if !status.idle() || !status.at.is_some_and(|at| at > ack) {
                return Ok(());
            }
            if cycle.stage == Stage::Touch {
                let trigger = wait
                    .trigger
                    .context("FluidNC did not report a successful probe contact")?;
                let near_xy = |p: Point| {
                    (p.x - wait.target.x).hypot(p.y - wait.target.y) <= probe::POSITION_EPSILON
                };
                ensure!(
                    near_xy(trigger)
                        && near_xy(position)
                        && trigger.z >= limits.lower_z - probe::POSITION_EPSILON
                        && trigger.z <= limits.travel_z + probe::POSITION_EPSILON,
                    "Probe result is outside the commanded move"
                );
                let height = trigger.z - cycle.wco.z + limits.trip_offset;
                cycle
                    .plan
                    .check_sample(&cycle.heights, height, limits, cycle.wco)?;
                let point = cycle.plan.samples[cycle.heights.len()].point;
                cycle.heights.push(height);
                Arc::make_mut(&mut self.s.probe_points).push((point, height));
                self.s.progress = cycle.heights.len() as f64 / cycle.plan.samples.len() as f64;
                cycle.stage = Stage::Raise;
            } else {
                if position.distance(wait.target) > probe::POSITION_EPSILON {
                    return Ok(());
                }
                ensure!(
                    !status.probe_active,
                    "Probe failed to release at travel height"
                );
                cycle.stage = if cycle.stage == Stage::Origin {
                    let origin = wait
                        .origin
                        .context("FluidNC did not report the G54 offset")?;
                    ensure!(
                        origin.distance(cycle.wco) <= probe::POSITION_EPSILON,
                        "Clear temporary coordinate or tool offsets before probing in G54"
                    );
                    Stage::Arm
                } else if cycle.stage == Stage::Arm {
                    Stage::Raise
                } else if cycle.stage == Stage::Travel {
                    Stage::Touch
                } else if cycle.heights.len() == cycle.plan.samples.len() {
                    Stage::Upload
                } else {
                    Stage::Travel
                };
            }
            cycle.wait = None;
        }
        if !status.idle() || self.pending.is_some() || !self.queue.is_empty() {
            return Ok(());
        }
        match cycle.stage {
            Stage::Upload => {
                if self.transfer.is_some() {
                    return Ok(());
                }
                let original = self.s.program.as_ref().unwrap();
                let generated =
                    cycle
                        .plan
                        .compensate(original, &cycle.heights, limits, cycle.wco)?;
                let program = Arc::new(
                    gcode::parse(&generated, self.s.options)
                        .context("Generated cutting program")?,
                );
                let base = self.http.clone();
                let (tx, rx) = mpsc::channel();
                self.transfer = Some(rx);
                self.s.transferring = true;
                self.s.phase = "Uploading and verifying compensated job".into();
                thread::spawn(move || {
                    let result = protocol::upload_file(
                        &base,
                        probe::FILE,
                        program.uploaded.as_bytes(),
                        |_| {},
                    )
                    .map(|info| (info, program));
                    let _ = tx.send(Transfer::ProbeDone(result));
                });
                return Ok(());
            }
            Stage::Start => {
                let last = cycle.plan.samples.last().unwrap().point;
                let parked = Point {
                    x: last.x + cycle.wco.x,
                    y: last.y + cycle.wco.y,
                    z: limits.travel_z,
                };
                ensure!(
                    position.distance(parked) <= probe::POSITION_EPSILON && !status.probe_active,
                    "Probe position changed while verifying the cutting file"
                );
                let next = self
                    .compensated
                    .take()
                    .context("Compensated file was not verified")?;
                self.start_cut(probe::FILE)?;
                self.uncompensated = self.s.program.replace(next);
                self.s.probing = false;
                self.probe = None;
                return Ok(());
            }
            _ => {}
        }
        let sample = cycle.heights.len();
        self.s.phase = format!("Probing contours · {}/{}", sample, cycle.plan.samples.len());
        let (command, target, rate) = match cycle.stage {
            Stage::Origin => (String::from("$#"), position, 1.0),
            Stage::Arm => (String::from("G21G90G94G54M5"), position, 1.0),
            Stage::Raise => (
                format!("G21G90G94G53G0Z{:.4}", limits.travel_z),
                Point {
                    z: limits.travel_z,
                    ..position
                },
                self.s.options.rapid.z * status.rapid_override,
            ),
            Stage::Travel => {
                ensure!(!status.probe_active, "Probe is active before XY travel");
                let p = cycle.plan.samples[sample].point;
                let target = Point {
                    x: p.x + cycle.wco.x,
                    y: p.y + cycle.wco.y,
                    z: limits.travel_z,
                };
                (
                    format!(
                        "G21G90G94G53G1X{:.4}Y{:.4}F{:.4}",
                        target.x, target.y, limits.travel_feed
                    ),
                    target,
                    limits
                        .travel_feed
                        .min(self.s.options.rapid.x)
                        .min(self.s.options.rapid.y)
                        * status.feed_override,
                )
            }
            Stage::Touch => {
                ensure!(
                    !status.probe_active
                        && (position.z - limits.travel_z).abs() <= probe::POSITION_EPSILON,
                    "Probe must be released at the configured travel height before descending"
                );
                (
                    format!(
                        "G21G90G94G38.2Z{:.4}F{:.4}",
                        limits.lower_z - cycle.wco.z,
                        limits.feed
                    ),
                    Point {
                        z: limits.lower_z,
                        ..position
                    },
                    limits.feed * status.feed_override,
                )
            }
            _ => unreachable!(),
        };
        let sent = Instant::now();
        let timeout = Duration::from_secs_f64(
            (position.distance(target) * 120.0 / rate.max(0.001) + 10.0).clamp(10.0, 900.0),
        );
        cycle.wait = Some(probe::Wait {
            sent,
            timeout,
            ack: None,
            target,
            trigger: None,
            origin: None,
        });
        self.link
            .as_mut()
            .context("Controller disconnected")?
            .command(&command)?;
        self.s.console(format!("> {command}"));
        self.pending = Some((command.into(), sent));
        Ok(())
    }

    fn action(&mut self, action: Action) -> Result<()> {
        if self.s.probing {
            match &action {
                Action::Stop => return self.stop_probe(),
                Action::Console(command) if command.trim() == "?" => {}
                _ => anyhow::bail!("Wait for contour probing to finish or press Stop"),
            }
        }
        match action {
            Action::ProbeSettings(settings) => {
                self.probe_settings = settings;
                self.s.probe_reference = false;
                self.s.probe_points = Arc::default();
            }
            Action::ProbeEnabled(enabled) => {
                ensure!(
                    !self.s.job && self.uncompensated.is_none(),
                    "Wait for the current job to finish"
                );
                self.s.probe_enabled =
                    enabled && self.s.program.as_deref().is_some_and(probe::requested);
                self.s.probe_points = Arc::default();
            }
            Action::ProbeReference(confirmed) => {
                ensure!(
                    !confirmed
                        || self.s.connected
                            && self.s.initialized
                            && self.s.status.fresh()
                            && self.s.status.idle()
                            && self.s.status.position_has_z,
                    "Confirm the Z reference while the connected controller is idle"
                );
                self.s.probe_reference = confirmed;
            }
            action @ (Action::ListFiles
            | Action::UploadFile { .. }
            | Action::DownloadFile { .. }) => {
                ensure!(
                    self.s.can_manage_files(),
                    "File transfers require an idle controller or Alarm, with the torch off"
                );
                ensure!(
                    self.jog.is_none()
                        && self.pending.is_none()
                        && self.queue.is_empty()
                        && self.stopping.is_none()
                        && self.reset_wait.is_none(),
                    "Wait for the current controller command to finish"
                );
                if let Action::UploadFile { path } = &action {
                    let name = path
                        .file_name()
                        .and_then(|name| name.to_str())
                        .context("Invalid local filename")?;
                    protocol::validate_filename(name)?;
                    if name == "plasma.nc" {
                        // An arbitrary replacement is not the verified, processed job.
                        self.s.ready = false;
                        self.need_upload = false;
                        self.need_verify = false;
                        self.failed_transfer = true;
                        self.s.upload =
                            "plasma.nc replaced through Files; reopen G-code before Run".into();
                    }
                }
                if let Action::DownloadFile { name, .. } = &action {
                    protocol::validate_filename(name)?;
                }
                let base = self.http.clone();
                let (tx, rx) = mpsc::channel();
                self.transfer = Some(rx);
                self.s.transferring = true;
                if self.s.error.as_deref() == Some(self.s.files_message.as_str()) {
                    self.s.error = None;
                }
                self.s.files_message = "Transferring controller files…".into();
                thread::spawn(move || {
                    let result = (|| -> Result<FilesResult> {
                        match action {
                            Action::ListFiles => {
                                Ok(FilesResult::Listed(protocol::list_files(&base)?))
                            }
                            Action::UploadFile { path } => {
                                let name = path
                                    .file_name()
                                    .and_then(|name| name.to_str())
                                    .unwrap()
                                    .to_owned();
                                let data = std::fs::read(&path)
                                    .with_context(|| format!("Read {}", path.display()))?;
                                let info = protocol::upload_file(&base, &name, &data, |message| {
                                    let _ = tx.send(Transfer::FilesMessage(message.into()));
                                })?;
                                Ok(FilesResult::Uploaded { name, info })
                            }
                            Action::DownloadFile { name, path } => {
                                let bytes = protocol::download_file(&base, &name, &path)?;
                                Ok(FilesResult::Downloaded { name, path, bytes })
                            }
                            _ => unreachable!(),
                        }
                    })();
                    let _ = tx.send(Transfer::FilesDone(result));
                });
            }
            Action::Load { name, text } => {
                ensure!(
                    !self.s.job
                        && !self.s.tracing
                        && !self.s.jog_restarting
                        && self.transfer.is_none(),
                    "Cannot replace a running, paused or uploading job"
                );
                ensure!(
                    !self.s.connected || !self.s.initialized || self.s.status.idle(),
                    "Wait until the controller is idle before opening a file"
                );
                let p = gcode::parse(&text, self.s.options)?;
                if probe::requested(&p) {
                    probe::Plan::new(&p)?;
                }
                self.s.probe_enabled = probe::requested(&p);
                self.s.probe_points = Arc::default();
                self.s.name = name;
                self.s.program = Some(Arc::new(p));
                self.s.ready = false;
                self.need_upload = true;
                self.failed_transfer = false;
                self.s.error = None;
                self.s.upload = "Awaiting connection / idle controller".into();
                self.s.phase.clear();
                self.tracker = Tracker {
                    last_feed: 1.0,
                    last_rapid: 1.0,
                    ..Default::default()
                };
                self.s.active = None;
                self.s.progress = 0.0;
                self.s.timing_uncertain = false;
                self.preview_dirty = true;
            }
            Action::Run => {
                ensure!(
                    self.s.can_run() && self.jog.is_none(),
                    "The current file must be verified and the controller idle before Run"
                );
                ensure!(
                    self.pending.is_none() && self.queue.is_empty(),
                    "Wait for the current controller command to finish"
                );
                // Rebase the preview and timing after jogging/setting the work origin.
                let original = &self.s.program.as_ref().unwrap().original;
                let parsed = gcode::parse(original, self.s.options)?;
                if parsed.uploaded != self.s.program.as_ref().unwrap().uploaded {
                    self.s.program = Some(Arc::new(parsed));
                    self.s.ready = false;
                    self.need_upload = true;
                    self.failed_transfer = false;
                    anyhow::bail!(
                        "Controller modes changed the processed file; uploading the updated job before Run"
                    );
                }
                self.s.program = Some(Arc::new(parsed));
                if self.s.probe_enabled {
                    self.start_probe()?;
                } else {
                    self.start_cut("plasma.nc")?;
                }
            }
            Action::Pause => {
                ensure!(self.s.connected && self.s.job, "No connected job to pause");
                self.realtime(&[protocol::HOLD])?;
                self.pause = PauseState::Holding;
                self.manual_job_hold = true;
                self.s.phase = "Holding motion…".into();
            }
            Action::Resume => {
                ensure!(self.stopping.is_none(), "Wait for Stop to finish");
                ensure!(
                    self.s.connected && self.s.status.held(),
                    "Wait for motion to be fully held"
                );
                match self.pause {
                    PauseState::Paused { was_lit: true } => {
                        self.realtime(&[protocol::TORCH_TOGGLE])?;
                        self.pause = PauseState::Restoring {
                            sent: Instant::now(),
                        };
                        self.s.phase = "Restoring torch…".into();
                    }
                    PauseState::Paused { was_lit: false } => {
                        self.realtime(&[protocol::RESUME])?;
                        self.pause = PauseState::None;
                        self.s.phase = "Running".into();
                    }
                    _ => {
                        anyhow::bail!("Wait until the torch-off state is confirmed before resuming")
                    }
                }
                self.s.pause_message = None;
                self.manual_job_hold = false;
            }
            Action::DismissPauseMessage(index) => {
                if self.s.pause_message == Some(index) {
                    self.s.pause_message = None;
                }
            }
            Action::Stop => {
                if self.stopping.is_some() {
                    self.reset_controller()?;
                    return Ok(());
                }
                if let Some(restore) = &mut self.trace_restore {
                    restore.phase = RestorePhase::WaitingReset;
                    restore.outcome = "Hull trace cancelled".into();
                }
                let jogging = self.jog.is_some() || self.s.status.state == "Jog";
                self.trace = None;
                self.s.tracing = self.trace_restore.is_some();
                self.jog = None;
                self.jog_restart = None;
                self.s.jog_restarting = false;
                self.queue.clear();
                if self.s.status.state.contains("Alarm") {
                    self.reset_controller()?;
                } else {
                    // The last report may still say Hold:0 just after Resume. Always
                    // request a stop and require a newer report before resetting.
                    self.realtime(&[if jogging {
                        protocol::JOG_CANCEL
                    } else {
                        protocol::HOLD
                    }])?;
                    self.pause = if jogging {
                        PauseState::None
                    } else {
                        PauseState::Holding
                    };
                    self.stopping = Some(Instant::now());
                    self.s.phase = "Stopping…".into();
                }
            }
            Action::Unlock => {
                ensure!(
                    self.s.connected && !self.s.job,
                    "Cannot unlock during a job"
                );
                self.queue.push_back("$X".into());
            }
            Action::Feed(byte) => {
                ensure!(
                    !self.s.tracing && !self.s.jog_override_active,
                    "Jogging or hull tracing is temporarily using feed override"
                );
                ensure!(
                    [0x90, 0x91, 0x92, 0x93, 0x94].contains(&byte),
                    "Invalid override"
                );
                self.realtime(&[byte])?;
                let current = i16::from(
                    self.user_feed
                        .unwrap_or((self.s.status.feed_override * 100.0).round() as u8),
                );
                self.user_feed = Some(match byte {
                    0x90 => 100,
                    0x91 => (current + 10).min(200) as u8,
                    0x92 => (current - 10).max(10) as u8,
                    0x93 => (current + 1).min(200) as u8,
                    0x94 => (current - 1).max(10) as u8,
                    _ => unreachable!(),
                });
                self.s.feed_override_pending = true;
                self.feed_restore_sent = Some(Instant::now());
                self.realtime(b"?")?;
                self.poll = Instant::now();
            }
            #[cfg(test)]
            Action::Jog { x, y, speed, step } => {
                ensure!(
                    x.is_finite() && y.is_finite() && (x != 0.0 || y != 0.0),
                    "Invalid jog direction"
                );
                let directions = [
                    if x == 0.0 { 0 } else { x.signum() as i8 },
                    if y == 0.0 { 0 } else { y.signum() as i8 },
                    0,
                ];
                let previous = self.jog.as_ref().map_or([0; 3], ManualJog::directions);
                let presses = std::array::from_fn(|i| {
                    if directions[i] != previous[i] {
                        i32::from(directions[i])
                    } else {
                        0
                    }
                });
                self.jog_input(directions, presses, speed, step, false)?;
            }
            Action::JogInput {
                directions,
                presses,
                speed,
                boosted,
                step,
            } => {
                self.jog_input(directions, presses, speed, step, boosted)?;
            }
            Action::JogTo {
                x,
                y,
                speed,
                boosted,
            } => {
                ensure!(
                    self.s.can_jog() && !self.s.status.torch && x.is_finite() && y.is_finite(),
                    "Jog to position requires an idle machine and finite coordinates"
                );
                ensure!(
                    speed.is_finite() && speed > 0.0 && (speed * 4.0).is_finite(),
                    "Invalid jog speed"
                );
                let was_sent = self.jog.as_ref().is_some_and(|jog| jog.sent);
                let mut jog = ManualJog::new(self.s.status.wpos, speed, Instant::now());
                jog.use_override = self.s.jog_override_supported == Some(true);
                jog.set_speed(speed, boosted);
                jog.go_to_xy(x, y);
                self.jog = Some(jog);
                if was_sent {
                    self.begin_jog_restart()?;
                }
                self.preview_dirty = true;
            }
            #[cfg(test)]
            Action::FinishJog => {
                if let Some(jog) = &self.jog {
                    let base = jog.speed / if jog.boosted { 4.0 } else { 1.0 };
                    self.jog_input([0; 3], [0; 3], base, 1.0, jog.boosted)?;
                }
            }
            Action::CancelJog => {
                if !self.s.tracing {
                    self.jog_restart = None;
                    self.s.jog_restarting = false;
                }
                if !self.s.tracing
                    && (self.jog.take().is_some()
                        || self.s.status.state == "Jog"
                        || self.queue.iter().any(|cmd| cmd.starts_with("$J="))
                        || self
                            .pending
                            .as_ref()
                            .is_some_and(|(cmd, _)| cmd.starts_with("$J=")))
                {
                    self.queue.retain(|c| !c.starts_with("$J="));
                    self.realtime(&[protocol::JOG_CANCEL])?;
                }
            }
            Action::SetCoordinate { axis, value } => {
                ensure!(
                    matches!(axis, 'X' | 'Y' | 'Z') && value.is_finite(),
                    "Invalid coordinate"
                );
                ensure!(
                    axis != 'Z' || self.s.status.position_has_z,
                    "The controller has no reported Z position"
                );
                self.set_work_coordinates(format!("{axis}{value:.6}"))?;
            }
            Action::SetWorkPosition { x, y } => {
                ensure!(x.is_finite() && y.is_finite(), "Invalid work coordinates");
                self.set_work_coordinates(format!("X{x:.6}Y{y:.6}"))?;
            }
            Action::Connect { address, http } => {
                ensure!(
                    !self.s.connected || !self.s.jog_override_active,
                    "Wait for jogging and feed override restoration before changing controller"
                );
                ensure!(
                    !self.s.job && !self.s.tracing && self.transfer.is_none(),
                    "Cannot change controller during a job or upload"
                );
                ensure!(
                    !address.contains(['\n', '\r']) && http.starts_with("http://"),
                    "Use a TCP host:port and an http:// URL"
                );
                if self.address != address {
                    self.user_feed = None;
                    self.feed_restore_sent = None;
                    self.s.feed_override_pending = false;
                    self.jog_override = self
                        .jog_recovery
                        .get(&address)
                        .map(JogOverride::interrupted);
                    self.s.jog_override_active = self.jog_override.is_some();
                    self.trace_restore = self
                        .trace_recovery
                        .get(&address)
                        .map(TraceRestore::interrupted);
                    self.cancel_trace_on_connect = self.trace_restore.is_some();
                }
                self.address = address;
                self.s.controller_address = self.address.clone();
                self.s.peer_ip = None;
                self.http = http.trim_end_matches('/').into();
                self.disconnected("Connection settings changed".into());
                self.reconnect = Instant::now();
            }
            Action::Console(command) => {
                let command = command.trim();
                ensure!(!command.is_empty(), "Enter a command");
                match command {
                    "?" => {
                        self.s.console("> ?");
                        self.console_realtime(b'?')?;
                    }
                    "!" => {
                        self.console_realtime(protocol::HOLD)?;
                        self.manual_job_hold = self.s.job;
                    }
                    "~" => self.console_realtime(protocol::RESUME)?,
                    _ => {
                        ensure!(
                            command.bytes().all(|b| (32..=126).contains(&b)),
                            "Enter one ASCII command line"
                        );
                        self.console_command(command)?;
                    }
                }
            }
            Action::JogSpeed { speed, boosted } => {
                ensure!(
                    speed.is_finite() && speed > 0.0 && (speed * 4.0).is_finite(),
                    "Invalid jog speed"
                );
                self.change_jog_speed(speed, boosted);
            }
            Action::TraceSpeed { boosted } => {
                let target = if boosted { 100 } else { 25 };
                if let Some(trace) = &self.trace
                    && trace.override_percent != target
                {
                    let sent = self.set_feed_override(target)?;
                    let trace = self.trace.as_mut().unwrap();
                    trace.override_percent = target;
                    trace.override_sent = Some(sent);
                }
            }
            Action::TraceHull { speed, boosted } => {
                ensure!(
                    self.s.can_jog()
                        && !self.s.jog_override_active
                        && !self.s.feed_override_pending
                        && self.s.status.idle()
                        && self.s.status.position_known
                        && !self.s.status.torch
                        && self.stopping.is_none()
                        && self.pending.is_none()
                        && self.queue.is_empty(),
                    "Hull tracing requires an idle machine with the torch off"
                );
                ensure!(self.jog.is_none(), "Wait for manual jogging to finish");
                ensure!(
                    speed.is_finite() && speed > 0.0 && (speed * 4.0).is_finite(),
                    "Invalid trace speed"
                );
                let original = &self
                    .s
                    .program
                    .as_ref()
                    .ok_or_else(|| anyhow::anyhow!("Open a job before tracing its hull"))?
                    .original;
                let program = gcode::parse(original, self.s.options)?;
                let mut hull = program.hull();
                ensure!(hull.len() >= 2, "This job has no XY extent to trace");
                let start = self.s.status.wpos;
                let closest = hull
                    .iter()
                    .enumerate()
                    .min_by(|(_, a), (_, b)| {
                        a.distance(Point { z: 0.0, ..start })
                            .total_cmp(&b.distance(Point { z: 0.0, ..start }))
                    })
                    .unwrap()
                    .0;
                hull.rotate_left(closest);
                hull.push(hull[0]);
                hull.push(Point { z: 0.0, ..start });
                let saved = SavedTrace {
                    feed: (self.s.status.feed_override * 100.0).round() as u8,
                    modal: self.trace_modal_restore(),
                };
                ensure!(
                    self.s.status.override_at.is_some(),
                    "Wait for a controller override report"
                );
                self.trace_recovery.begin(&self.address, saved.clone())?;
                if program.uploaded != self.s.program.as_ref().unwrap().uploaded {
                    self.need_upload = true;
                    self.failed_transfer = false;
                    self.s.ready = false;
                }
                self.s.program = Some(Arc::new(program));
                self.preview_dirty = true;
                self.s.tracing = true;
                self.s.phase = "Tracing hull…".into();
                self.s.error = None;
                self.s
                    .log(format!("Tracing hull at {speed:.0} mm/min with torch off"));
                self.trace_restore = Some(TraceRestore {
                    saved,
                    phase: RestorePhase::Tracing,
                    outcome: "Hull trace complete; returned to starting position".into(),
                });
                self.trace = Some(Trace {
                    points: hull,
                    next: 0,
                    sent: None,
                    nominal_feed: speed * 4.0,
                    override_percent: if boosted { 100 } else { 25 },
                    override_sent: None,
                    prepared: false,
                });
            }
            Action::CancelTrace => {
                if self.trace.is_some() || self.trace_restore.is_some() {
                    self.action(Action::Stop)?;
                }
            }
        }
        Ok(())
    }
    fn advance_pause(&mut self) -> Result<()> {
        if !self.s.job || self.stopping.is_some() {
            self.pending_program_pause = None;
            self.s.pause_message = None;
        }
        if !self.s.connected {
            return Ok(());
        }
        match self.pause {
            PauseState::Holding if self.s.status.state.starts_with("Hold") => {
                let was_lit = self.s.status.torch;
                if was_lit {
                    self.realtime(&[protocol::TORCH_TOGGLE])?;
                    self.pause = PauseState::TurningOff {
                        was_lit,
                        sent: Instant::now(),
                    };
                    self.s.phase = "Turning torch off…".into();
                } else if self.s.status.held() {
                    self.pause = PauseState::Paused { was_lit: false };
                    self.s.phase = "Paused · torch off".into();
                }
            }
            PauseState::TurningOff { was_lit, sent } => {
                if !self.s.status.torch
                    && self.s.status.held()
                    && self.s.status.accessory_at.is_some_and(|t| t > sent)
                {
                    self.pause = PauseState::Paused { was_lit };
                    self.s.phase = "Paused · torch off".into();
                } else if sent.elapsed() > Duration::from_secs(5) {
                    self.realtime(&[protocol::RESET])?;
                    self.s.job = false;
                    self.pause = PauseState::None;
                    anyhow::bail!("Torch-off confirmation timed out; job aborted");
                }
            }
            PauseState::Restoring { sent } => {
                if self.s.status.torch && self.s.status.accessory_at.is_some_and(|t| t > sent) {
                    self.realtime(&[protocol::RESUME])?;
                    self.pause = PauseState::None;
                    self.s.phase = "Running".into();
                } else if sent.elapsed() > Duration::from_secs(5) {
                    self.realtime(&[protocol::RESET])?;
                    self.s.job = false;
                    self.pause = PauseState::None;
                    anyhow::bail!("Torch restore confirmation timed out; job aborted");
                }
            }
            _ => {}
        }
        if matches!(self.pause, PauseState::None) && self.s.job && self.s.status.state == "Run" {
            self.s.phase = "Running".into();
        }
        Ok(())
    }
    fn change_jog_speed(&mut self, speed: f64, boosted: bool) {
        if let Some(jog) = &mut self.jog {
            jog.set_speed(speed, boosted);
        }
    }
    fn advance_jog_probe(&mut self) {
        if self.s.jog_override_supported.is_none()
            && Instant::now() >= self.jog_probe_after
            && self.s.can_jog()
            && self.s.status.idle()
            && !self.s.status.torch
            && self.jog.as_ref().is_none_or(|jog| !jog.sent)
            && self.jog_override.is_none()
            && self.stopping.is_none()
            && self.reset_wait.is_none()
            && self.pending.is_none()
            && self.queue.is_empty()
        {
            self.queue.push_back(jog_override::PROBE.into());
        }
    }
    fn prepare_jog_override(&mut self) -> Result<bool> {
        let target = if self.jog.as_ref().unwrap().boosted {
            100
        } else {
            25
        };
        if self.jog_override.is_none() {
            if self.s.jog_override_active {
                self.action(Action::CancelJog)?;
                anyhow::bail!(
                    "Jog override recovery state is unavailable; use the console to inspect the controller"
                );
            }
            if self.s.status.override_at.is_none() {
                if self.poll.elapsed() > Duration::from_millis(50) {
                    self.realtime(b"?")?;
                    self.poll = Instant::now();
                }
                return Ok(false);
            }
            let percent = (self.s.status.feed_override * 100.0).round();
            ensure!(
                self.s.status.override_at.is_some() && (10.0..=200.0).contains(&percent),
                "Wait for the controller's feed override before jogging"
            );
            let saved = self.user_feed.unwrap_or(percent as u8);
            self.user_feed = Some(saved);
            self.jog_recovery.begin(&self.address, saved)?;
            self.jog_override = Some(JogOverride::interrupted(saved));
            self.s.jog_override_active = true;
        }
        let lease = self.jog_override.as_mut().unwrap();
        if lease.restoring || lease.target != target {
            lease.restoring = false;
            lease.target = target;
            lease.sent = None;
            lease.warned = false;
            lease.confirmed = false;
        }
        let matches_target = (self.s.status.feed_override * 100.0 - f64::from(target)).abs() < 0.5;
        if lease.confirmed && !matches_target {
            lease.confirmed = false;
            lease.sent = None;
        }
        if lease.sent.is_none() {
            // Starting with Shift while already at 100% needs no register
            // change. Avoid waiting for a sparse, unchanged Ov report.
            if matches_target && self.s.status.fresh() {
                lease.sent = Some(Instant::now());
                lease.confirmed = true;
                return Ok(true);
            }
            let sent = self.set_feed_override(target)?;
            self.jog_override.as_mut().unwrap().sent = Some(sent);
            return Ok(false);
        }
        let sent = lease.sent.unwrap();
        if (lease.confirmed || self.s.status.override_at.is_some_and(|at| at > sent))
            && matches_target
        {
            lease.confirmed = true;
            return Ok(true);
        }
        if sent.elapsed() > Duration::from_secs(3) {
            self.action(Action::CancelJog)?;
            anyhow::bail!("Jog feed override was not confirmed; jogging cancelled");
        }
        if self.poll.elapsed() > Duration::from_millis(50) {
            self.realtime(b"?")?;
            self.poll = Instant::now();
        }
        Ok(false)
    }
    fn advance_jog_override(&mut self) -> Result<()> {
        if self.jog_override.is_none()
            || self.jog.is_some()
            || !self.s.connected
            || !self.s.initialized
            || !self.s.status.fresh()
            || !(self.s.status.idle() || self.s.status.state == "Alarm")
            || self.stopping.is_some()
            || self.reset_wait.is_some()
            || self
                .pending
                .as_ref()
                .is_some_and(|(cmd, _)| cmd.starts_with("$J="))
            || self.queue.iter().any(|cmd| cmd.starts_with("$J="))
        {
            return Ok(());
        }
        let lease = self.jog_override.as_mut().unwrap();
        if !lease.restoring {
            lease.interrupt();
        }
        let target = lease.saved;
        if let Some(sent) = lease.sent {
            if self.s.status.override_at.is_some_and(|at| at > sent)
                && (self.s.status.feed_override * 100.0 - f64::from(target)).abs() < 0.5
            {
                self.jog_recovery.finish(&self.address)?;
                self.jog_override = None;
                self.s.jog_override_active = false;
                return Ok(());
            }
            if sent.elapsed() < Duration::from_secs(3) {
                if self.poll.elapsed() > Duration::from_millis(50) {
                    self.realtime(b"?")?;
                    self.poll = Instant::now();
                }
                return Ok(());
            }
            if !lease.warned {
                lease.warned = true;
                self.fail(
                    "Jog feed override restoration not confirmed; Run remains blocked".into(),
                );
            }
        }
        let sent = self.set_feed_override(target)?;
        self.jog_override.as_mut().unwrap().sent = Some(sent);
        Ok(())
    }
    fn begin_jog_restart(&mut self) -> Result<()> {
        // A direction change or held release must discard the old travel.
        // Speed changes alone keep the planner running and update future F words.
        self.queue.retain(|cmd| !cmd.starts_with("$J="));
        self.realtime(&[protocol::JOG_CANCEL])?;
        self.jog_restart = Some(JogRestart {
            started: Instant::now(),
            fence: None,
            polled: Instant::now(),
        });
        self.s.jog_restarting = true;
        Ok(())
    }
    fn advance_jog_restart(&mut self) -> Result<()> {
        let Some(restart) = &self.jog_restart else {
            return Ok(());
        };
        if self.jog.is_none() {
            self.jog_restart = None;
            self.s.jog_restarting = false;
            return Ok(());
        }
        if restart.started.elapsed() > Duration::from_secs(5) {
            self.jog = None;
            self.trace = None;
            self.s.tracing = false;
            self.jog_restart = None;
            self.s.jog_restarting = false;
            self.s.phase = "Jog restart cancelled".into();
            self.realtime(&[protocol::JOG_CANCEL])?;
            anyhow::bail!("Jog restart timed out; motion cancelled");
        }
        if self.pending.is_some() || !self.s.connected {
            return Ok(());
        }
        if restart.fence.is_none() {
            // Run after network input has drained and the old packet's ack
            // arrived. An earlier cancel can be ignored if that packet had not
            // started yet. Do not discard its ack or send replacement motion.
            self.realtime(&[protocol::JOG_CANCEL, b'?'])?;
            let restart = self.jog_restart.as_mut().unwrap();
            restart.fence = Some(Instant::now());
            restart.polled = Instant::now();
            self.poll = Instant::now();
            return Ok(());
        }
        if !self.s.status.idle()
            || !self.s.status.fresh()
            || !self.s.status.position_known
            || !self.s.status.wco_known
            || self.s.status.at <= restart.fence
            || self.s.status.torch
        {
            if restart.polled.elapsed() >= Duration::from_millis(50) {
                self.realtime(b"?")?;
                self.jog_restart.as_mut().unwrap().polled = Instant::now();
                self.poll = Instant::now();
            }
            return Ok(());
        }
        let current = self.s.status.wpos;
        if let Some(jog) = &mut self.jog {
            jog.rebase(current, Instant::now());
        }
        self.jog_restart = None;
        self.s.jog_restarting = false;
        Ok(())
    }
    fn jog_input(
        &mut self,
        directions: [i8; 3],
        presses: [i32; 3],
        speed: f64,
        step: f64,
        boosted: bool,
    ) -> Result<()> {
        ensure!(
            self.s.can_jog() && !self.s.status.torch && self.stopping.is_none(),
            "Jogging requires an idle machine and torch off"
        );
        ensure!(
            speed.is_finite()
                && speed > 0.0
                && (speed * 4.0).is_finite()
                && step.is_finite()
                && step > 0.0
                && directions.iter().all(|d| (-1..=1).contains(d)),
            "Invalid jog input"
        );
        ensure!(
            (directions[2] == 0 && presses[2] == 0) || self.s.can_jog_z(),
            "Z jogging needs a reported position and Z acceleration"
        );
        let now = Instant::now();
        let jog = self.jog.get_or_insert_with(|| {
            let mut jog = ManualJog::new(self.s.status.wpos, speed, now);
            jog.use_override = self.s.jog_override_supported == Some(true);
            jog
        });
        jog.observe(self.s.status.wpos, now);
        let changed = jog.input(directions, presses, step, now);
        jog.set_speed(speed, boosted);
        if changed && !jog.sent {
            // Nothing has entered the jog queue yet, so apply held-release
            // cancellation locally. Waiting for a realtime cancel/restart
            // would leave the original increment ready to start later.
            jog.rebase(self.s.status.wpos, now);
            jog.sent = false;
        }
        if changed && jog.sent && self.jog_restart.is_none() {
            self.begin_jog_restart()?;
        }
        self.preview_dirty = true;
        Ok(())
    }
    fn advance_jog(&mut self) -> Result<()> {
        let Some(jog) = &self.jog else {
            return Ok(());
        };
        if !jog.released() && jog.heartbeat.elapsed() > Duration::from_millis(250)
            || !self.s.can_jog()
            || (jog.directions()[2] != 0 || (jog.target.z - self.s.status.wpos.z).abs() > 0.01)
                && !self.s.can_jog_z()
            || self.s.status.torch
        {
            self.action(Action::CancelJog)?;
            return Ok(());
        }
        if self.s.jog_override_supported.is_none() {
            return Ok(());
        }
        if jog.use_override && !self.prepare_jog_override()? {
            return Ok(());
        }
        let jog = self.jog.as_mut().unwrap();
        jog.observe(self.s.status.wpos, Instant::now());
        if self.jog_restart.is_some()
            || self.pending.is_some()
            || !self.queue.is_empty()
            || self.s.status.planner_free.is_some_and(|free| free < 2)
        {
            return Ok(());
        }
        let now = Instant::now();
        let direction = jog.motion_direction(now);
        if let Some(lookahead) = self.s.jog_lookahead(
            direction,
            jog.nominal_feed,
            jog.active_speed,
            self.jog_ack_delay,
        ) {
            jog.extend(
                self.s.status.wpos,
                lookahead.refill + lookahead.segment,
                now,
            );
            if let Some(point) = jog.next_point(lookahead.segment, now) {
                if jog.sent && jog.cursor.distance(self.s.status.wpos) > lookahead.refill + 0.001 {
                    return Ok(());
                }
                let mut axes = String::new();
                if point.x != jog.cursor.x || point.y != jog.cursor.y {
                    axes = format!("X{:.5}Y{:.5}", point.x, point.y);
                }
                if point.z != jog.cursor.z {
                    axes.push_str(&format!("Z{:.5}", point.z));
                }
                self.queue.push_back(
                    format!(
                        "$J=G21G90{axes}F{:.1}{}",
                        jog.nominal_feed,
                        if jog.use_override { "P1" } else { "" },
                    )
                    .into(),
                );
                jog.cursor = point;
                jog.sent = true;
                jog.sent_at = Some(Instant::now());
                jog.active_speed = jog.speed;
                return Ok(());
            }
        }
        if jog.released()
            && self.s.status.idle()
            && (self.s.status.wpos.distance(jog.target) < 0.01
                || jog
                    .sent_at
                    .is_some_and(|sent| sent.elapsed() >= Duration::from_millis(500)))
            && jog
                .sent_at
                .is_none_or(|sent| self.s.status.at.is_some_and(|at| at > sent))
        {
            self.jog = None;
        }
        Ok(())
    }
    fn reset_controller(&mut self) -> Result<()> {
        self.s.probe_reference = false;
        if let Some(lease) = &mut self.jog_override {
            lease.interrupt();
        }
        // Save the confirmed final stop for a future connection. This does not
        // write controller offsets or request coordinate restoration on reset.
        if self.s.status.fresh()
            && self
                .stopping
                .is_none_or(|started| self.s.status.at.is_some_and(|at| at > started))
            && (self.s.status.held() || self.s.status.idle())
            && self.s.status.position_known
            && self.s.status.wco_known
            && let Err(e) = self.coordinates.record(&self.address, self.s.status.wpos)
        {
            self.fail(format!("Cannot checkpoint stopped position: {e:#}"));
        }
        self.realtime(&[protocol::RESET])?;
        self.s.feed_override_pending = self.user_feed.is_some();
        self.feed_restore_sent = None;
        self.s.job = false;
        self.s.tracing = self.trace_restore.is_some();
        self.trace = None;
        self.stopping = None;
        self.pause = PauseState::None;
        self.jog = None;
        self.jog_restart = None;
        self.s.jog_restarting = false;
        self.s.ready = false;
        self.queue.clear();
        self.pending = None;
        self.s.initialized = false;
        self.init_started = false;
        self.selected_work_system = false;
        // Stop keeps FluidNC's live coordinates. Reinitialize reporting and
        // settings, but never reapply a checkpoint during this connection.
        self.coordinate_recovery = CoordinateRecovery::Ready;
        self.got_units = false;
        self.auto_reports = false;
        self.reset_wait = Some(Instant::now());
        if let Some(restore) = &mut self.trace_restore {
            restore.phase = RestorePhase::WaitingIdle;
        }
        self.s.phase = "Stopped".into();
        self.need_verify = self.s.program.is_some();
        self.s.log("Job stopped; controller reset");
        Ok(())
    }
    fn advance_stop(&mut self) -> Result<()> {
        let Some(started) = self.stopping else {
            return Ok(());
        };
        if self.s.status.fresh()
            && self.s.status.at.is_some_and(|at| at > started)
            && (self.s.status.held() || self.s.status.idle())
        {
            self.reset_controller()?;
        } else if started.elapsed() > Duration::from_secs(5) {
            self.reset_controller()?;
            anyhow::bail!(
                "Motion hold timed out; issued an immediate reset. Check the controller alarm before continuing"
            );
        }
        Ok(())
    }
    fn trace_modal_restore(&self) -> String {
        let o = self.s.options;
        format!(
            "{}{}{}G{}F{:.8}",
            if o.initial_mm { "G21" } else { "G20" },
            if o.initial_absolute { "G90" } else { "G91" },
            if o.initial_feed_per_minute {
                "G94"
            } else {
                "G93"
            },
            o.initial_motion,
            o.initial_feed / if o.initial_mm { 1.0 } else { 25.4 }
        )
    }
    fn set_feed_override(&mut self, target: u8) -> Result<Instant> {
        ensure!((10..=200).contains(&target), "Invalid feed override");
        let mut bytes = vec![0x90];
        let difference = i16::from(target) - 100;
        let coarse = if difference >= 0 { 0x91 } else { 0x92 };
        let fine = if difference >= 0 { 0x93 } else { 0x94 };
        bytes.extend(std::iter::repeat_n(
            coarse,
            difference.unsigned_abs() as usize / 10,
        ));
        bytes.extend(std::iter::repeat_n(
            fine,
            difference.unsigned_abs() as usize % 10,
        ));
        bytes.push(b'?');
        self.realtime(&bytes)?;
        self.poll = Instant::now();
        Ok(Instant::now())
    }
    fn advance_feed_override(&mut self) -> Result<()> {
        let Some(target) = self.user_feed else {
            return Ok(());
        };
        if self.jog_override.is_some()
            || self.trace_restore.is_some()
            || !self.s.connected
            || !self.s.status.fresh()
        {
            return Ok(());
        }
        let confirmed = self
            .s
            .status
            .override_at
            .is_some_and(|at| self.feed_restore_sent.is_none_or(|sent| at > sent));
        if confirmed && (self.s.status.feed_override * 100.0 - f64::from(target)).abs() < 0.5 {
            self.s.feed_override_pending = false;
            self.feed_restore_sent = None;
            return Ok(());
        }
        self.s.feed_override_pending = true;
        if self
            .feed_restore_sent
            .is_some_and(|sent| sent.elapsed() < Duration::from_secs(3))
            || self.s.status.override_at.is_none()
        {
            if self.poll.elapsed() > Duration::from_millis(50) {
                self.realtime(b"?")?;
                self.poll = Instant::now();
            }
            return Ok(());
        }
        // Never change the register under active motion or during cleanup.
        if !self.s.initialized
            || self.s.job
            || !(self.s.status.idle() || self.s.status.state == "Alarm")
            || self.stopping.is_some()
            || self.reset_wait.is_some()
            || self.pending.is_some()
            || !self.queue.is_empty()
        {
            return Ok(());
        }
        let timed_out = self.feed_restore_sent.is_some();
        self.feed_restore_sent = Some(self.set_feed_override(target)?);
        if timed_out {
            anyhow::bail!("User feed override restoration not confirmed; Run remains blocked");
        }
        Ok(())
    }
    fn queue_trace(&mut self, text: String) {
        self.queue.push_back(QueuedCommand { text, trace: true });
    }
    fn fail_trace_restore(&mut self, reason: String) {
        if let Some(restore) = &mut self.trace_restore {
            restore.phase = RestorePhase::Failed;
        }
        self.queue.retain(|cmd| !cmd.trace);
        self.s.phase = "Hull trace restoration failed".into();
        self.fail(format!(
            "Hull trace restoration failed: {reason}. Use Cancel hull trace or Stop to retry"
        ));
    }
    fn advance_trace_restore(&mut self) -> Result<()> {
        let Some(restore) = &self.trace_restore else {
            return Ok(());
        };
        if matches!(
            restore.phase,
            RestorePhase::Tracing | RestorePhase::WaitingReset | RestorePhase::Failed
        ) || !self.s.connected
            || !self.s.status.fresh()
            || self.stopping.is_some()
            || self.pending.is_some()
            || !self.queue.is_empty()
        {
            return Ok(());
        }
        let alarm = self.s.status.state == "Alarm";
        if !alarm && (!self.s.initialized || !self.s.status.idle()) {
            return Ok(());
        }
        match restore.phase {
            RestorePhase::WaitingIdle if !alarm => {
                let modal = restore.saved.modal_restore();
                if modal != restore.saved.modal {
                    self.s.log("Restoring trace modes with G0; saved motion mode cannot be restored as a stationary command");
                }
                self.queue_trace(modal);
                self.queue_trace("$G".into());
                self.trace_restore.as_mut().unwrap().phase = RestorePhase::ModalQueued;
            }
            RestorePhase::WaitingIdle | RestorePhase::ModalQueued => {
                let target = restore.saved.feed;
                let sent = self.set_feed_override(target)?;
                self.trace_restore.as_mut().unwrap().phase = RestorePhase::Override { sent };
            }
            RestorePhase::Override { sent } => {
                if self.s.status.override_at.is_some_and(|at| at > sent)
                    && (self.s.status.feed_override * 100.0 - f64::from(restore.saved.feed)).abs()
                        < 0.5
                {
                    self.trace_recovery.finish(&self.address)?;
                    let restore = self.trace_restore.take().unwrap();
                    self.s.tracing = false;
                    self.s.phase = restore.outcome.clone();
                    self.s.log(restore.outcome);
                } else if sent.elapsed() > Duration::from_secs(3) {
                    self.fail_trace_restore("Feed override restoration not confirmed".into());
                } else if self.poll.elapsed() > Duration::from_millis(50) {
                    self.realtime(b"?")?;
                    self.poll = Instant::now();
                }
            }
            _ => {}
        }
        Ok(())
    }
    fn advance_trace(&mut self) -> Result<()> {
        let Some(trace) = &self.trace else {
            return Ok(());
        };
        if self.s.status.torch {
            self.action(Action::Stop)?;
            anyhow::bail!("Hull trace stopped because the torch was reported on");
        }
        if self.s.status.state == "Alarm" {
            self.trace = None;
            if let Some(restore) = &mut self.trace_restore {
                restore.phase = RestorePhase::WaitingIdle;
                restore.outcome = "Hull trace stopped by alarm".into();
            }
            self.queue.retain(|cmd| !cmd.trace);
            return Ok(());
        }
        if !self.s.connected
            || !self.s.status.fresh()
            || self.stopping.is_some()
            || self.pending.is_some()
            || !self.queue.is_empty()
        {
            return Ok(());
        }
        if !trace.prepared {
            if trace.override_sent.is_none() {
                let sent = self.set_feed_override(trace.override_percent)?;
                self.trace.as_mut().unwrap().override_sent = Some(sent);
                return Ok(());
            }
            if trace
                .override_sent
                .is_some_and(|at| at.elapsed() > Duration::from_secs(3))
            {
                self.action(Action::Stop)?;
                anyhow::bail!("Trace feed override was not confirmed; trace cancelled");
            }
            if self.s.status.override_at <= trace.override_sent
                || (self.s.status.feed_override * 100.0 - f64::from(trace.override_percent)).abs()
                    > 0.5
            {
                if self.poll.elapsed() > Duration::from_millis(50) {
                    self.realtime(b"?")?;
                    self.poll = Instant::now();
                }
                return Ok(());
            }
            self.queue_trace("G21G90G94M5".into());
            self.trace.as_mut().unwrap().prepared = true;
            return Ok(());
        }
        if trace.next == trace.points.len() {
            if self.s.status.idle()
                && self.s.status.at > trace.sent
                && self.s.status.wpos.distance(Point {
                    z: self.s.status.wpos.z,
                    ..*trace.points.last().unwrap()
                }) < 0.01
            {
                self.trace = None;
                self.trace_restore.as_mut().unwrap().phase = RestorePhase::WaitingIdle;
                self.s.phase = "Restoring feed override…".into();
            }
            return Ok(());
        }
        if self.s.status.planner_free.is_some_and(|free| free < 2) {
            return Ok(());
        }
        let target = trace.points[trace.next];
        let command = format!(
            "G21G90G94G1X{:.5}Y{:.5}F{:.1}",
            target.x, target.y, trace.nominal_feed
        );
        self.queue_trace(command);
        let trace = self.trace.as_mut().unwrap();
        trace.next += 1;
        self.s.phase = format!("Tracing hull · {}/{}", trace.next, trace.points.len());
        Ok(())
    }
    fn advance_transfer(&mut self) {
        if self.preview_dirty
            && self.s.initialized
            && self.s.status.idle()
            && self.s.status.position_known
            && !self.s.job
            && !self.s.tracing
            && self.jog.is_none()
            && self.jog_restart.is_none()
            && self.pending.is_none()
            && self.queue.is_empty()
            && self.transfer.is_none()
        {
            self.preview_dirty = false;
            if let Some(program) = &self.s.program {
                match gcode::parse(&program.original, self.s.options) {
                    Ok(parsed) => {
                        if parsed.uploaded != program.uploaded {
                            self.need_upload = true;
                            self.s.ready = false;
                        }
                        self.s.program = Some(Arc::new(parsed));
                    }
                    Err(e) => {
                        self.s.ready = false;
                        self.failed_transfer = true;
                        self.fail(format!("{e:#}"));
                    }
                }
            }
        }
        if let Some(rx) = &self.transfer {
            let events: Vec<_> = rx.try_iter().collect();
            for event in events {
                match event {
                    Transfer::FilesMessage(message) => self.s.files_message = message,
                    Transfer::FilesDone(result) => {
                        self.transfer = None;
                        self.s.transferring = false;
                        match result {
                            Ok(FilesResult::Listed(files)) => {
                                self.s.files_message =
                                    format!("{} files on controller", files.len());
                                self.s.files = files;
                            }
                            Ok(FilesResult::Uploaded { name, info }) => {
                                self.s.files.retain(|file| file.name != name);
                                self.s.files.push(protocol::RemoteFile {
                                    name: name.clone(),
                                    bytes: info.bytes,
                                });
                                self.s.files.sort_by(|a, b| a.name.cmp(&b.name));
                                self.s.free = info.free;
                                self.s.files_message = format!(
                                    "Uploaded {name} · {} bytes · contents verified",
                                    info.bytes
                                );
                                self.s.log(self.s.files_message.clone());
                            }
                            Ok(FilesResult::Downloaded { name, path, bytes }) => {
                                self.s.files_message = format!(
                                    "Downloaded {name} · {bytes} bytes → {}",
                                    path.display()
                                );
                                self.s.log(self.s.files_message.clone());
                            }
                            Err(error) => {
                                self.s.files_message = format!("File transfer failed: {error:#}");
                                self.fail(self.s.files_message.clone());
                            }
                        }
                    }
                    Transfer::ProbeDone(result) => {
                        self.transfer = None;
                        self.s.transferring = false;
                        if let Some(cycle) = &mut self.probe
                            && cycle.stage == Stage::Upload
                        {
                            match result {
                                Ok((info, program)) => {
                                    self.s.free = info.free;
                                    self.s.phase = "Compensated file verified".into();
                                    self.compensated = Some(program);
                                    cycle.stage = Stage::Start;
                                }
                                Err(error) => {
                                    self.clear_probe();
                                    self.fail(format!("Compensated upload failed: {error:#}"));
                                }
                            }
                        }
                    }
                    Transfer::Message(message) => self.s.upload = message,
                    Transfer::Done(result) => {
                        self.transfer = None;
                        self.s.transferring = false;
                        match result {
                            Ok(info) => {
                                self.s.ready = self.s.connected;
                                self.need_upload = false;
                                self.need_verify = false;
                                self.s.free = info.free;
                                self.s.upload = format!(
                                    "Verified plasma.nc · {} bytes · contents match",
                                    info.bytes
                                );
                                self.s.log(self.s.upload.clone());
                            }
                            Err(e) => {
                                self.s.ready = false;
                                self.failed_transfer = true;
                                self.s.upload =
                                    "Upload / verification failed — reopen the file to retry"
                                        .into();
                                self.fail(format!("{e:#}"));
                            }
                        }
                    }
                }
            }
        }
        if self.transfer.is_none()
            && !self.failed_transfer
            && (self.need_upload || self.need_verify)
            && self.s.connected
            && self.s.initialized
            && self.s.status.fresh()
            && self.s.status.idle()
            && !self.s.job
            && !self.s.tracing
            && self.jog.is_none()
            && self.jog_restart.is_none()
            && self.pending.is_none()
            && self.queue.is_empty()
            && self.s.status.position_known
            && self.s.status.wco_known
        {
            let Some(program) = self.s.program.clone() else {
                return;
            };
            let base = self.http.clone();
            let upload = self.need_upload;
            let (tx, rx) = mpsc::channel();
            self.transfer = Some(rx);
            self.s.transferring = true;
            self.s.ready = false;
            thread::spawn(move || {
                let result = if upload {
                    protocol::upload(&base, &program.uploaded, |message| {
                        let _ = tx.send(Transfer::Message(message.into()));
                    })
                } else {
                    protocol::verify(&base, &program.uploaded)
                };
                let _ = tx.send(Transfer::Done(result));
            });
        }
    }
}

trait LinkOption<'a> {
    fn context_link(self) -> Result<&'a mut Link>;
}
impl<'a> LinkOption<'a> for Option<&'a mut Link> {
    fn context_link(self) -> Result<&'a mut Link> {
        self.ok_or_else(|| anyhow::anyhow!("Controller is disconnected"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gcode::Point;

    #[test]
    fn hidden_status_reports_preserve_visible_console_history() {
        let mut snapshot = Snapshot::default();
        snapshot.console("> G1X100F60");
        snapshot.console("ok");
        let visible = snapshot.console_output.clone();
        for i in 0..1200 {
            snapshot.console(format!("<Run|MPos:{i},0,0>"));
        }
        assert_eq!(snapshot.console.len(), 1000);
        assert!(Arc::ptr_eq(&visible, &snapshot.console_output));
        assert_eq!(snapshot.console_output[0], "> G1X100F60");
        assert_eq!(snapshot.console_output[1], "ok");
        let old = snapshot.clone();
        snapshot.console("[MSG:Done]");
        assert_eq!(old.console_output.len(), 2);
        assert_eq!(snapshot.console_output.len(), 3);
        for i in 0..1000 {
            snapshot.console(format!("reply {i}"));
        }
        assert_eq!(snapshot.console_output.len(), 1000);
        assert_eq!(snapshot.console_output[0], "reply 0");
    }

    fn connected_worker() -> (crate::simulator::Simulator, Worker) {
        let sim = crate::simulator::Simulator::legacy().unwrap();
        let (_tx, rx) = mpsc::channel();
        let mut worker = Worker::new(
            sim.address.clone(),
            sim.http.clone(),
            rx,
            Arc::new(Mutex::new(Snapshot::default())),
        );
        worker.link = Some(Link::connect(&sim.address).unwrap());
        worker.s.connected = true;
        worker.s.initialized = true;
        worker.s.jog_override_supported = Some(false);
        worker.s.acceleration = [Some(100.0); 2];
        worker.s.planner_blocks = Some(16);
        worker.got_units = true;
        worker
            .s
            .status
            .update("<Idle|MPos:10,20,0|WCO:0,0,0|Ov:100,100,100>", false);
        (sim, worker)
    }

    // A separate, deterministic 1D planner model: it accelerates at the configured
    // rate, assumes a stop at the last received endpoint, has finite planner slots,
    // and delays both command acknowledgements and position reports. Unlike the
    // loopback simulator, it does not teleport to commanded targets.
    fn check_sustained_speed(acceleration: f64, blocks: usize, one_way: f64) {
        let (_sim, mut worker) = connected_worker();
        worker
            .s
            .status
            .update("<Idle|MPos:0,0,0|WCO:0,0,0|Ov:100,100,100>", false);
        worker.s.acceleration = [Some(acceleration); 2];
        worker.s.planner_blocks = Some(blocks);
        worker
            .action(Action::Jog {
                x: 1.0,
                y: 0.0,
                speed: 3000.0,
                step: 0.1,
            })
            .unwrap();
        struct InFlight {
            command: QueuedCommand,
            endpoint: f64,
            sent: f64,
            arrives: f64,
            acknowledged: Option<f64>,
        }
        let mut in_flight: Option<InFlight> = None;
        let mut planner: VecDeque<f64> = VecDeque::new();
        let mut reports: VecDeque<(f64, f64, f64, bool)> = VecDeque::new();
        let (mut position, mut velocity) = (0.0_f64, 0.0_f64);
        let (mut next_report, mut last_report) = (0.0, 0.0);
        let duration = 50.0 / acceleration + 5.0;
        let dt = 0.002;
        let mut sustained = 50.0_f64;
        let mut max_blocks = 0;
        for tick in 0..(duration / dt).ceil() as usize {
            let now = tick as f64 * dt;
            if let Some(&endpoint) = planner.back() {
                let braking_speed = (2.0 * acceleration * (endpoint - position).max(0.0)).sqrt();
                let desired = 50.0_f64.min(braking_speed);
                let next_velocity = if desired > velocity {
                    (velocity + acceleration * dt).min(desired)
                } else {
                    (velocity - acceleration * dt).max(desired)
                };
                position = (position + (velocity + next_velocity) * 0.5 * dt).min(endpoint);
                velocity = if position >= endpoint {
                    0.0
                } else {
                    next_velocity
                };
                while planner
                    .front()
                    .is_some_and(|&point| point <= position + 1e-9)
                {
                    planner.pop_front();
                }
            } else {
                velocity = 0.0;
            }
            if let Some(packet) = &mut in_flight
                && now >= packet.arrives
                && packet.acknowledged.is_none()
                && planner.len() < blocks - 1
            {
                planner.push_back(packet.endpoint);
                packet.acknowledged = Some(now + one_way);
                max_blocks = max_blocks.max(planner.len());
            }
            if in_flight
                .as_ref()
                .is_some_and(|packet| packet.acknowledged.is_some_and(|ack| now >= ack))
            {
                let packet = in_flight.take().unwrap();
                worker.pending = Some((
                    packet.command,
                    Instant::now() - Duration::from_secs_f64(now - packet.sent),
                ));
                worker.line("ok").unwrap();
            }
            if now >= next_report {
                reports.push_back((now + one_way, position, velocity, !planner.is_empty()));
                next_report = now + 0.1;
            }
            while reports.front().is_some_and(|sample| now >= sample.0) {
                let (_, position, velocity, moving) = reports.pop_front().unwrap();
                worker.s.status.wpos.x = position;
                worker.s.status.feed = velocity * 60.0;
                worker.s.status.state = if moving { "Jog" } else { "Idle" }.into();
                last_report = now;
            }
            worker.s.status.at = Some(Instant::now() - Duration::from_secs_f64(now - last_report));
            if let Some(jog) = &mut worker.jog {
                jog.heartbeat = Instant::now();
            }
            worker.jog.as_mut().unwrap().axes[0].pressed =
                Some(Instant::now() - Duration::from_secs(1));
            worker.advance_jog().unwrap();
            if in_flight.is_none()
                && let Some(command) = worker.queue.pop_front()
            {
                let endpoint = worker.jog.as_ref().unwrap().cursor.x;
                worker.pending = Some((command.clone(), Instant::now()));
                in_flight = Some(InFlight {
                    command,
                    endpoint,
                    sent: now,
                    arrives: now + one_way,
                    acknowledged: None,
                });
            }
            if now > duration - 2.0 {
                sustained = sustained.min(velocity);
            }
        }
        assert!(
            sustained >= 49.5,
            "a={acceleration}, slots={blocks}, RTT={}: sustained {sustained} mm/s",
            one_way * 2.0
        );
        assert!(
            max_blocks < blocks - 1,
            "a={acceleration}, slots={blocks}, one-way={one_way}: {max_blocks} planner blocks used, sustained {sustained}"
        );
    }

    #[test]
    fn jog_reaches_full_speed_with_acceleration_and_delayed_feedback() {
        for (acceleration, slots, one_way) in
            [(100.0, 16, 0.03), (100.0, 10, 0.07), (5.0, 10, 0.07)]
        {
            check_sustained_speed(acceleration, slots, one_way);
        }
    }

    #[test]
    fn lookahead_uses_the_limiting_axis_and_waits_for_actual_controller_settings() {
        let (_sim, mut worker) = connected_worker();
        worker.s.acceleration = [Some(100.0), Some(25.0)];
        worker.s.options.rapid.y = 600.0;
        worker.s.status.at = Some(Instant::now());
        // Direction (.6,.8): Y limits speed to 12.5 mm/s and path
        // acceleration to 31.25 mm/s². Braking needs 2.5 mm, plus margin.
        let lookahead = worker
            .s
            .jog_lookahead(
                Point {
                    x: 0.6,
                    y: 0.8,
                    z: 0.0,
                },
                3000.0,
                3000.0,
                0.01,
            )
            .unwrap();
        assert!((4.625..4.65).contains(&lookahead.refill));
        assert!((lookahead.segment - 1.25).abs() < 1e-9);
        worker.s.acceleration[0] = None;
        assert!(!worker.s.can_jog());
        worker
            .line("$/axes/x/acceleration_mm_per_sec2=nan")
            .unwrap();
        assert!(!worker.s.can_jog());
        worker.line("$/axes/x/acceleration_mm_per_sec2=80").unwrap();
        assert!(worker.s.can_jog());
        worker.line("Grbl 4.1 [FluidNC reboot]").unwrap();
        assert_eq!(worker.s.acceleration, [None; 2]);
        assert_eq!(worker.s.planner_blocks, None);
        assert!(!worker.s.can_jog());
    }

    #[test]
    fn offset_report_before_ack_survives_restore_verification() {
        let (_sim, mut worker) = connected_worker();
        let target = Point {
            x: 42.0,
            y: 25.0,
            z: 0.0,
        };
        worker.coordinates.record(&worker.address, target).unwrap();
        worker.coordinate_recovery = CoordinateRecovery::Writing;
        worker.pending = Some(("G10L20P1X42Y25Z0".into(), Instant::now()));
        worker.s.status.wco_known = false;
        worker.s.status.position_known = false;
        worker.line("<Idle|MPos:10,20,0|WCO:-32,-5,0>").unwrap();
        worker.line("ok").unwrap();
        assert!(!worker.recover_coordinates().unwrap());
        worker.line("<Idle|MPos:10,20,0>").unwrap();
        assert!(worker.recover_coordinates().unwrap());
        assert_eq!(worker.s.status.wpos, target);
        assert_eq!(worker.s.status.mpos.x, 10.0);
    }

    #[test]
    fn quick_taps_accumulate_and_use_explicit_absolute_mm_commands() {
        let (_sim, mut worker) = connected_worker();
        worker
            .action(Action::JogInput {
                directions: [0, 0, 0],
                presses: [2, 1, 0],
                speed: 600.0,
                step: 0.25,
                boosted: false,
            })
            .unwrap();
        assert_eq!(
            worker.jog.as_ref().unwrap().target,
            Point {
                x: 10.5,
                y: 20.25,
                z: 0.0
            }
        );
        worker.advance_jog().unwrap();
        assert_eq!(worker.queue[0], "$J=G21G90X10.50000Y20.25000F600.0");
        assert!(worker.jog.as_ref().unwrap().released());
        worker.advance_jog().unwrap();
        assert_eq!(worker.queue.len(), 1);
        let command = worker.queue.pop_front().unwrap();
        worker.pending = Some((command, Instant::now()));
        worker.line("ok").unwrap();
        worker.line("<Idle|MPos:10.5,20.25,0>").unwrap();
        worker.advance_jog().unwrap();
        assert!(worker.jog.is_none());
    }
    #[test]
    fn unsent_held_release_never_starts_after_a_pending_command_finishes() {
        let (_sim, mut worker) = connected_worker();
        worker.pending = Some(("$G".into(), Instant::now()));
        worker
            .action(Action::JogInput {
                directions: [1, 0, 0],
                presses: [1, 0, 0],
                speed: 600.0,
                step: 100.0,
                boosted: false,
            })
            .unwrap();
        worker.jog.as_mut().unwrap().axes[0].pressed =
            Some(Instant::now() - Duration::from_millis(200));
        worker.advance_jog().unwrap();
        assert!(worker.queue.is_empty());
        worker
            .action(Action::JogInput {
                directions: [0, 0, 0],
                presses: [0, 0, 0],
                speed: 600.0,
                step: 100.0,
                boosted: false,
            })
            .unwrap();
        assert!(!worker.jog.as_ref().unwrap().sent);
        assert!(!worker.s.jog_restarting);
        worker.line("ok").unwrap();
        for _ in 0..3 {
            worker.advance_jog().unwrap();
        }
        assert!(
            worker.queue.is_empty(),
            "A released hold must not launch delayed motion"
        );
        assert!(worker.jog.is_none());
    }

    #[test]
    fn unsent_simple_tap_still_finishes_after_a_pending_command() {
        let (_sim, mut worker) = connected_worker();
        worker.pending = Some(("$G".into(), Instant::now()));
        worker
            .action(Action::JogInput {
                directions: [1, 0, 0],
                presses: [1, 0, 0],
                speed: 600.0,
                step: 1.0,
                boosted: false,
            })
            .unwrap();
        worker
            .action(Action::JogInput {
                directions: [0, 0, 0],
                presses: [0, 0, 0],
                speed: 600.0,
                step: 1.0,
                boosted: false,
            })
            .unwrap();
        worker.line("ok").unwrap();
        worker.advance_jog().unwrap();
        assert_eq!(worker.queue.len(), 1);
        assert_eq!(worker.queue[0], "$J=G21G90X11.00000Y20.00000F600.0");
    }

    #[test]
    fn unsent_held_release_preserves_the_other_axis_still_held() {
        let (_sim, mut worker) = connected_worker();
        worker.pending = Some(("$G".into(), Instant::now()));
        worker
            .action(Action::JogInput {
                directions: [1, 1, 0],
                presses: [1, 1, 0],
                speed: 600.0,
                step: 100.0,
                boosted: false,
            })
            .unwrap();
        for axis in &mut worker.jog.as_mut().unwrap().axes {
            axis.pressed = Some(Instant::now() - Duration::from_millis(200));
        }
        worker
            .action(Action::JogInput {
                directions: [0, 1, 0],
                presses: [0, 0, 0],
                speed: 600.0,
                step: 100.0,
                boosted: false,
            })
            .unwrap();
        worker.line("ok").unwrap();
        worker.advance_jog().unwrap();
        assert_eq!(worker.queue.len(), 1);
        assert_eq!(worker.queue[0], "$J=G21G90X10.00000Y21.00000F600.0");
    }

    #[test]
    fn held_release_cancels_and_resumes_only_the_still_held_axis() {
        let (_sim, mut worker) = connected_worker();
        worker
            .action(Action::JogInput {
                directions: [1, 1, 0],
                presses: [1, 1, 0],
                speed: 600.0,
                step: 1.0,
                boosted: false,
            })
            .unwrap();
        let ago = Instant::now() - Duration::from_secs(1);
        for axis in &mut worker.jog.as_mut().unwrap().axes {
            axis.pressed = Some(ago);
        }
        worker.advance_jog().unwrap();
        worker.queue.clear();
        worker.line("<Jog|MPos:11.5,21.5,0>").unwrap();
        worker
            .action(Action::JogInput {
                directions: [0, 1, 0],
                presses: [0, 0, 0],
                speed: 600.0,
                step: 1.0,
                boosted: false,
            })
            .unwrap();
        assert!(worker.s.jog_restarting);
        worker.advance_jog_restart().unwrap();
        worker.line("<Idle|MPos:11.8,21.8,0>").unwrap();
        worker.advance_jog_restart().unwrap();
        worker.advance_jog().unwrap();
        let cmd = worker.queue.pop_front().unwrap();
        assert!(cmd.starts_with("$J=G21G90X11.80000Y"), "{cmd}");
        assert!(worker.jog.as_ref().unwrap().target.y > 21.8);
        worker.action(Action::CancelJog).unwrap();
        assert!(worker.jog.is_none() && worker.queue.is_empty());
    }
    #[test]
    fn a_controller_clamped_jog_resets_to_actual_position_after_idle_grace() {
        let (_sim, mut worker) = connected_worker();
        worker
            .action(Action::JogInput {
                directions: [0, 0, 0],
                presses: [1, 0, 0],
                speed: 600.0,
                step: 1.0,
                boosted: false,
            })
            .unwrap();
        worker.advance_jog().unwrap();
        worker.queue.clear();
        worker.jog.as_mut().unwrap().sent_at = Some(Instant::now() - Duration::from_millis(600));
        report_stopped(
            &mut worker,
            Point {
                x: 10.5,
                y: 20.0,
                z: 0.0,
            },
        );
        worker.advance_jog().unwrap();
        assert!(worker.jog.is_none());
        worker
            .action(Action::JogInput {
                directions: [0, 0, 0],
                presses: [-1, 0, 0],
                speed: 600.0,
                step: 1.0,
                boosted: false,
            })
            .unwrap();
        assert_eq!(worker.jog.as_ref().unwrap().target.x, 9.5);
    }

    #[test]
    fn planner_slots_and_input_heartbeat_gate_jog_commands() {
        let (_sim, mut worker) = connected_worker();
        worker
            .action(Action::Jog {
                x: 1.0,
                y: 0.0,
                speed: 600.0,
                step: 1.0,
            })
            .unwrap();
        worker.s.status.planner_free = Some(1);
        worker.advance_jog().unwrap();
        assert!(worker.queue.is_empty());
        worker.s.status.planner_free = Some(2);
        worker.advance_jog().unwrap();
        assert_eq!(worker.queue.len(), 1);
        worker.jog.as_mut().unwrap().heartbeat = Instant::now() - Duration::from_millis(251);
        worker.advance_jog().unwrap();
        assert!(worker.jog.is_none() && worker.queue.is_empty());
        assert!(worker.s.console.back().unwrap().contains("cancel jog"));
    }

    #[test]
    fn controller_file_transfers_block_motion_and_overlapping_operations() {
        let (_sim, mut worker) = connected_worker();
        worker.s.ready = true;
        worker.action(Action::ListFiles).unwrap();
        assert!(worker.s.transferring);
        assert!(!worker.s.can_run() && !worker.s.can_jog());
        assert!(worker.action(Action::Run).is_err());
        assert!(
            worker
                .action(Action::Jog {
                    x: 1.0,
                    y: 0.0,
                    speed: 600.0,
                    step: 1.0
                })
                .is_err()
        );
        worker.action(Action::Console("$G".into())).unwrap();
        assert!(worker.action(Action::ListFiles).is_err());
        assert!(
            worker
                .action(Action::Load {
                    name: "other.nc".into(),
                    text: "G0X1".into()
                })
                .is_err()
        );
        assert!(
            worker
                .action(Action::Connect {
                    address: "127.0.0.1:1".into(),
                    http: "http://127.0.0.1:1".into()
                })
                .is_err()
        );
    }

    #[test]
    fn controller_files_reject_active_motion_and_allow_uninitialized_alarm() {
        let (_sim, mut worker) = connected_worker();
        for state in ["Run", "Jog", "Hold:0", "Hold:1"] {
            worker.s.status.state = state.into();
            assert!(worker.action(Action::ListFiles).is_err());
        }
        worker.s.status.state = "Idle".into();
        worker.s.status.torch = true;
        assert!(worker.action(Action::ListFiles).is_err());
        worker.s.status.torch = false;
        worker.s.status.state = "Alarm".into();
        worker.s.initialized = false;
        worker.action(Action::ListFiles).unwrap();
        assert!(worker.s.transferring);
    }

    fn report_stopped(worker: &mut Worker, position: Point) {
        worker
            .line(&format!(
                "<Idle|MPos:{},{},{}|WCO:0,0,0|FS:0,0>",
                position.x, position.y, position.z
            ))
            .unwrap();
    }
    #[test]
    fn shift_updates_future_jog_feeds_without_cancel_or_rebasing() {
        let (_sim, mut worker) = connected_worker();
        worker
            .action(Action::Jog {
                x: 1.0,
                y: 0.0,
                speed: 600.0,
                step: 100.0,
            })
            .unwrap();
        worker.advance_jog().unwrap();
        let cmd = worker.queue.pop_front().unwrap();
        worker.pending = Some((cmd, Instant::now()));
        worker
            .action(Action::JogSpeed {
                speed: 2400.0,
                boosted: false,
            })
            .unwrap();
        assert!(worker.jog_restart.is_none());
        assert!(
            !worker
                .s
                .console
                .iter()
                .any(|line| line.contains("cancel jog"))
        );
        assert!(worker.pending.as_ref().unwrap().0.ends_with("F600.0"));
        worker.line("ok").unwrap();
        report_stopped(
            &mut worker,
            Point {
                x: 10.4,
                y: 20.0,
                z: 0.0,
            },
        );
        worker.advance_jog().unwrap();
        let command = worker.queue.pop_front().unwrap();
        assert!(command.ends_with("F2400.0"));
        assert_eq!(worker.jog.as_ref().unwrap().target.x, 110.0);
        worker
            .action(Action::JogSpeed {
                speed: 600.0,
                boosted: false,
            })
            .unwrap();
        assert!(worker.jog_restart.is_none());
        assert!(
            !worker
                .s
                .console
                .iter()
                .any(|line| line.contains("cancel jog"))
        );
        worker.action(Action::CancelJog).unwrap();
        report_stopped(
            &mut worker,
            Point {
                x: 11.0,
                y: 20.0,
                z: 0.0,
            },
        );
        worker.advance_jog_restart().unwrap();
        worker.advance_jog().unwrap();
        assert!(worker.jog.is_none() && worker.queue.is_empty());
    }

    #[test]
    fn jog_saves_user_selection_even_before_feed_button_reports_arrive() {
        let (_sim, mut worker) = connected_worker();
        worker.s.jog_override_supported = Some(true);
        for _ in 0..5 {
            worker.action(Action::Feed(0x92)).unwrap();
        }
        assert_eq!(worker.s.status.feed_override, 1.0);
        worker
            .jog_input([0; 3], [1, 0, 0], 600.0, 1.0, false)
            .unwrap();
        worker.advance_jog().unwrap();
        assert_eq!(worker.jog_override.as_ref().unwrap().saved, 50);
        worker.line("<Idle|MPos:10,20,0|Ov:25,100,100>").unwrap();
        worker.jog = None;
        worker.advance_jog_override().unwrap();
        worker.line("<Idle|MPos:10,20,0|Ov:50,100,100>").unwrap();
        worker.advance_jog_override().unwrap();
        worker.advance_feed_override().unwrap();
        assert!(worker.jog_override.is_none());
        assert_eq!(worker.user_feed, Some(50));
        assert!(!worker.s.feed_override_pending);
    }

    #[test]
    fn job_end_blocks_run_until_a_new_report_confirms_the_selected_feed() {
        let (_sim, mut worker) = connected_worker();
        worker.s.ready = true;
        worker.line("<Idle|MPos:10,20,0|Ov:50,100,100>").unwrap();
        worker.finish();
        worker.queue.clear();
        worker.advance_feed_override().unwrap();
        assert!(
            !worker.s.can_run(),
            "A pre-completion report is insufficient"
        );
        worker.line("<Idle|MPos:10,20,0|Ov:100,100,100>").unwrap();
        worker.advance_feed_override().unwrap();
        assert!(!worker.s.can_run());
        assert!(worker.action(Action::Run).is_err());
        // Expire restoration without confirmation: keep Run blocked and retry.
        worker.feed_restore_sent = Some(Instant::now() - Duration::from_secs(4));
        assert!(worker.advance_feed_override().is_err());
        assert!(!worker.s.can_run());
        worker.line("<Idle|MPos:10,20,0|Ov:50,100,100>").unwrap();
        worker.advance_feed_override().unwrap();
        assert!(worker.s.can_run());
        assert_eq!(worker.user_feed, Some(50));
    }

    #[test]
    fn opted_in_jog_shift_bypasses_pending_ack_and_restoration_gates_run() {
        let (_sim, mut worker) = connected_worker();
        worker.s.jog_override_supported = Some(true);
        worker
            .line("<Idle|MPos:10,20,0|WCO:0,0,0|Ov:133,100,100>")
            .unwrap();
        worker.s.ready = true;
        worker
            .jog_input([0; 3], [1, 0, 0], 600.0, 100.0, false)
            .unwrap();
        worker.advance_jog().unwrap();
        assert!(worker.queue.is_empty());
        assert_eq!(worker.jog_override.as_ref().unwrap().saved, 133);
        assert!(!worker.s.can_run());
        worker.line("<Idle|MPos:10,20,0|Ov:25,100,100>").unwrap();
        worker.advance_jog().unwrap();
        let cmd = worker.queue.pop_front().unwrap();
        assert!(cmd.ends_with("F2400.0P1"));
        worker.pending = Some((cmd, Instant::now()));
        let cursor = worker.jog.as_ref().unwrap().cursor;
        worker
            .action(Action::JogSpeed {
                speed: 600.0,
                boosted: true,
            })
            .unwrap();
        worker.advance_jog().unwrap();
        assert_eq!(worker.jog_override.as_ref().unwrap().target, 100);
        assert_eq!(worker.jog.as_ref().unwrap().cursor, cursor);
        assert!(worker.pending.is_some() && worker.queue.is_empty());
        assert!(
            !worker
                .s
                .console
                .iter()
                .any(|line| line.contains("cancel jog"))
        );
        worker.pending = None;
        worker.jog = None;
        worker.line("<Idle|MPos:11,20,0|Ov:100,100,100>").unwrap();
        worker.advance_jog_override().unwrap();
        assert!(worker.s.jog_override_active && !worker.s.can_run());
        worker.line("<Idle|MPos:11,20,0|Ov:133,100,100>").unwrap();
        worker.advance_jog_override().unwrap();
        assert!(!worker.s.jog_override_active && worker.s.can_run());
    }

    #[test]
    fn jog_probe_only_accepts_ok_and_treats_unused_words_as_legacy() {
        let (_sim, mut worker) = connected_worker();
        worker.s.jog_override_supported = None;
        worker.pending = Some((jog_override::PROBE.into(), Instant::now()));
        worker.line("error:8").unwrap();
        assert_eq!(worker.s.jog_override_supported, None);
        assert!(worker.s.error.is_none());
        worker.advance_jog_probe();
        assert!(worker.queue.is_empty());
        worker.jog_probe_after = Instant::now();
        worker.advance_jog_probe();
        assert_eq!(worker.queue.pop_front().unwrap(), jog_override::PROBE);
        worker.pending = Some((jog_override::PROBE.into(), Instant::now()));
        worker.line("error:36").unwrap();
        assert_eq!(worker.s.jog_override_supported, Some(false));
        assert!(worker.s.error.is_none());
        worker
            .jog_input([0; 3], [1, 0, 0], 600.0, 1.0, false)
            .unwrap();
        worker.advance_jog().unwrap();
        assert!(worker.queue.pop_front().unwrap().ends_with("F600.0"));
        assert!(worker.jog_override.is_none());
    }

    #[test]
    fn jog_input_speed_changes_allow_high_feeds_without_cancelling() {
        let (_sim, mut worker) = connected_worker();
        for (speed, presses) in [(6000.0, [1, 0, 0]), (24000.0, [0; 3]), (6000.0, [0; 3])] {
            worker
                .jog_input([1, 0, 0], presses, speed, 200.0, false)
                .unwrap();
            worker.advance_jog().unwrap();
            worker.queue.clear();
            assert_eq!(worker.jog.as_ref().unwrap().speed, speed);
            assert!(worker.jog_restart.is_none());
        }
        assert!(
            !worker
                .s
                .console
                .iter()
                .any(|line| line.contains("cancel jog"))
        );
        for speed in [0.0, -1.0, f64::INFINITY, f64::NAN] {
            assert!(
                worker
                    .action(Action::JogSpeed {
                        speed,
                        boosted: false
                    })
                    .is_err()
            );
        }
    }

    #[test]
    fn restoration_waits_for_fresh_post_write_evidence_instead_of_failing_on_silence() {
        let (_sim, mut worker) = connected_worker();
        let target = Point {
            x: 42.0,
            y: 25.0,
            z: 0.0,
        };
        worker.coordinates.record(&worker.address, target).unwrap();
        let started = Instant::now() - Duration::from_secs(3);
        worker.coordinate_recovery = CoordinateRecovery::Verifying(started);
        worker.s.status.at = Some(started - Duration::from_millis(1));
        assert!(!worker.recover_coordinates().unwrap());
        assert!(matches!(
            worker.coordinate_recovery,
            CoordinateRecovery::Verifying(_)
        ));
        assert!(worker.s.error.is_none());
        worker.s.status.position_known = false;
        worker.s.status.at = Some(Instant::now());
        assert!(!worker.recover_coordinates().unwrap());
        assert!(worker.s.error.is_none());
        worker.line("<Idle|MPos:10,20,0|WCO:-32,-5,0>").unwrap();
        assert!(worker.recover_coordinates().unwrap());
    }

    #[test]
    fn console_stays_available_in_all_states_and_cannot_consume_main_channel_ack() {
        let (_sim, mut worker) = connected_worker();
        worker.s.initialized = false;
        worker.coordinate_recovery = CoordinateRecovery::Failed;
        worker.s.job = true;
        worker.s.tracing = true;
        worker.s.transferring = true;
        worker.s.jog_restarting = true;
        worker.pending = Some(("$LocalFS/Run=plasma.nc".into(), Instant::now()));
        for state in [
            "Idle", "Run", "Jog", "Hold:0", "Hold:1", "Alarm", "Door:0", "Sleep",
        ] {
            worker.s.status.state = state.into();
            worker.action(Action::Console("$G".into())).unwrap();
            worker.action(Action::Console("!".into())).unwrap();
            worker.action(Action::Console("~".into())).unwrap();
            worker.action(Action::Console("?".into())).unwrap();
        }
        let deadline = Instant::now() + Duration::from_secs(2);
        while !worker.console_pending.is_empty() {
            worker.console_network().unwrap();
            assert!(Instant::now() < deadline);
            thread::sleep(Duration::from_millis(5));
        }
        assert!(worker.s.job);
        assert!(
            worker
                .pending
                .as_ref()
                .unwrap()
                .0
                .starts_with("$LocalFS/Run=")
        );
        assert!(matches!(
            worker.coordinate_recovery,
            CoordinateRecovery::Failed
        ));
        worker.s.tracing = false;
        worker.action(Action::Console("!".into())).unwrap();
        worker.action(Action::Console("~".into())).unwrap();
        worker.action(Action::Console("?".into())).unwrap();
    }
    fn start_trace(worker: &mut Worker) {
        worker.s.program = Some(Arc::new(
            gcode::parse("G21G90\nG0X0Y0\nG1X10F600\nY10\nX0\nY0", worker.s.options).unwrap(),
        ));
        worker
            .action(Action::TraceHull {
                speed: 600.0,
                boosted: false,
            })
            .unwrap();
        worker.advance_trace().unwrap();
        worker
            .line("<Idle|MPos:10,20,0|WCO:0,0,0|Ov:25,100,100>")
            .unwrap();
        worker.advance_trace().unwrap();
        assert_eq!(worker.queue[0], "G21G90G94M5");
        let setup = worker.queue.pop_front().unwrap();
        worker.pending = Some((setup, Instant::now()));
        worker.line("ok").unwrap();
    }
    #[test]
    fn trace_queues_normal_g1_vertices_and_shift_only_changes_override() {
        let (_sim, mut worker) = connected_worker();
        start_trace(&mut worker);
        let points = worker.trace.as_ref().unwrap().points.clone();
        for point in &points {
            worker.advance_trace().unwrap();
            let command = worker.queue.pop_front().unwrap();
            assert_eq!(
                command.text,
                format!("G21G90G94G1X{:.5}Y{:.5}F2400.0", point.x, point.y)
            );
            assert!(command.trace);
            worker.pending = Some((command, Instant::now()));
            worker.line("ok").unwrap();
        }
        let before = worker.trace.as_ref().unwrap().next;
        worker.action(Action::TraceSpeed { boosted: true }).unwrap();
        assert_eq!(worker.trace.as_ref().unwrap().override_percent, 100);
        worker
            .action(Action::TraceSpeed { boosted: false })
            .unwrap();
        assert_eq!(worker.trace.as_ref().unwrap().override_percent, 25);
        assert_eq!(worker.trace.as_ref().unwrap().next, before);
        assert!(worker.queue.is_empty());
        assert!(!worker.s.console.iter().any(|s| s.contains("cancel jog")));
        assert!(worker.action(Action::Feed(0x91)).is_err());
        worker.action(Action::CancelTrace).unwrap();
        assert!(worker.stopping.is_some());
        assert!(worker.trace_restore.is_some());
        assert!(worker.s.console.back().unwrap().contains("feed hold"));
    }

    #[test]
    fn trace_completion_waits_for_physical_idle_and_confirmed_override_restoration() {
        let (_sim, mut worker) = connected_worker();
        start_trace(&mut worker);
        while worker.trace.as_ref().unwrap().next < worker.trace.as_ref().unwrap().points.len() {
            worker.advance_trace().unwrap();
            let cmd = worker.queue.pop_front().unwrap();
            worker.pending = Some((cmd, Instant::now()));
            worker.line("ok").unwrap();
        }
        worker.advance_trace().unwrap();
        assert!(
            worker.trace.is_some(),
            "An old Idle report cannot complete the trace"
        );
        report_stopped(
            &mut worker,
            Point {
                x: 10.0,
                y: 20.0,
                z: 0.0,
            },
        );
        worker.advance_trace().unwrap();
        assert!(worker.trace.is_none() && worker.s.tracing);
        worker.advance_trace_restore().unwrap();
        while let Some(cmd) = worker.queue.pop_front() {
            worker.pending = Some((cmd, Instant::now()));
            worker.line("ok").unwrap();
        }
        worker.advance_trace_restore().unwrap();
        worker.advance_trace_restore().unwrap();
        assert!(worker.s.tracing && !worker.s.can_run() && !worker.s.can_manage_files());
        worker.line("<Idle|MPos:10,20,0|Ov:100,100,100>").unwrap();
        worker.advance_trace_restore().unwrap();
        assert!(!worker.s.tracing && worker.trace_restore.is_none());
    }

    #[test]
    fn cancel_trace_restarts_recovery_in_every_restore_phase() {
        for phase in [
            RestorePhase::WaitingReset,
            RestorePhase::WaitingIdle,
            RestorePhase::ModalQueued,
            RestorePhase::Override {
                sent: Instant::now(),
            },
            RestorePhase::Failed,
        ] {
            let (_sim, mut worker) = connected_worker();
            start_trace(&mut worker);
            worker.trace = None;
            worker.trace_restore.as_mut().unwrap().phase = phase;
            worker.queue_trace("$G".into());
            worker.action(Action::CancelTrace).unwrap();
            assert!(worker.stopping.is_some());
            assert!(worker.s.tracing && worker.queue.is_empty());
            assert!(matches!(
                worker.trace_restore.as_ref().unwrap().phase,
                RestorePhase::WaitingReset
            ));
            report_stopped(&mut worker, Point::default());
            worker.advance_stop().unwrap();
            assert!(worker.reset_wait.is_some());
            assert!(matches!(
                worker.trace_restore.as_ref().unwrap().phase,
                RestorePhase::WaitingIdle
            ));
        }
    }

    #[test]
    fn rejected_trace_restoration_blocks_motion_without_resetting_or_repeating() {
        let (_sim, mut worker) = connected_worker();
        start_trace(&mut worker);
        worker.trace = None;
        worker.trace_restore.as_mut().unwrap().phase = RestorePhase::WaitingIdle;
        worker.advance_trace_restore().unwrap();
        let command = worker.queue.pop_front().unwrap();
        worker.pending = Some((command, Instant::now()));
        worker.line("error:20").unwrap();
        assert!(worker.queue.is_empty());
        assert!(worker.stopping.is_none() && worker.reset_wait.is_none());
        assert!(matches!(
            worker.trace_restore.as_ref().unwrap().phase,
            RestorePhase::Failed
        ));
        assert!(worker.s.tracing && !worker.s.can_jog() && !worker.s.can_run());
        assert!(worker.trace_recovery.get(&worker.address).is_some());
        assert!(
            worker
                .s
                .error
                .as_ref()
                .unwrap()
                .contains("Cancel hull trace")
        );
        let logs = worker.s.console.len();
        for _ in 0..10 {
            worker.advance_trace_restore().unwrap();
        }
        assert_eq!(worker.s.console.len(), logs);
        assert!(worker.queue.is_empty());
        worker.action(Action::CancelTrace).unwrap();
        assert!(worker.stopping.is_some());
    }

    #[test]
    fn trace_override_restore_timeout_reports_once_and_allows_cancellation() {
        let (_sim, mut worker) = connected_worker();
        start_trace(&mut worker);
        worker.trace = None;
        worker.trace_restore.as_mut().unwrap().phase = RestorePhase::Override {
            sent: Instant::now() - Duration::from_secs(4),
        };
        worker.advance_trace_restore().unwrap();
        assert!(matches!(
            worker.trace_restore.as_ref().unwrap().phase,
            RestorePhase::Failed
        ));
        let logs = worker.s.log.len();
        worker.advance_trace_restore().unwrap();
        assert_eq!(worker.s.log.len(), logs);
        worker.action(Action::CancelTrace).unwrap();
        assert!(worker.stopping.is_some());
    }

    #[test]
    fn fluidnc_modal_feed_is_already_mm_per_minute_in_inch_mode() {
        let (_tx, rx) = mpsc::channel();
        let mut worker = Worker::new(
            "127.0.0.1:1".into(),
            "http://127.0.0.1:1".into(),
            rx,
            Arc::new(Mutex::new(Snapshot::default())),
        );
        worker
            .line("[GC:G1 G54 G17 G20 G90 G94 M5 M9 T0 F60 S0]")
            .unwrap();
        assert!(!worker.s.options.initial_mm);
        assert_eq!(worker.s.options.initial_feed, 60.0);
        let p = gcode::parse("X1", worker.s.options).unwrap();
        assert!((p.total.feed - 25.4).abs() < 1e-9);
    }
    #[test]
    fn tracker_accounts_for_historical_override() {
        let p = gcode::parse("G1X100F60\nG1X200", ParseOptions::default()).unwrap();
        let mut tracker = Tracker {
            last_feed: 2.0,
            last_rapid: 1.0,
            ..Default::default()
        };
        let mut status = Status {
            line: Some(2),
            wpos: Point {
                x: 100.0,
                ..Default::default()
            },
            feed_override: 1.0,
            ..Default::default()
        };
        tracker.elapsed = 50.0;
        tracker.sample(&p, &status);
        assert_eq!(tracker.expected_motion, 50.0);
        assert_eq!(tracker.coefficient(), 1.0);
        assert_eq!(
            p.total
                .minus(tracker.completed)
                .seconds(1.0, 1.0, tracker.coefficient()),
            100.0
        );
        status.wpos.x = 150.0;
        tracker.elapsed = 100.0;
        tracker.sample(&p, &status);
        assert_eq!(tracker.coefficient(), 1.0);
    }
    #[test]
    fn normal_job_stop_saves_final_held_coordinates_before_reset() {
        let (_sim, mut worker) = connected_worker();
        let previous = worker.s.status.wpos;
        worker
            .coordinates
            .record(&worker.address, previous)
            .unwrap();
        worker.s.job = true;
        worker
            .line("<Run|MPos:15,13,2|WCO:5,-7,2|FS:600,1|A:S>")
            .unwrap();
        worker.pending = Some(("$LocalFS/Run=plasma.nc".into(), Instant::now()));
        worker.action(Action::Stop).unwrap();
        worker
            .line("<Hold:0|MPos:19,16,3|FS:0,0|Ov:100,100,100>")
            .unwrap();
        let stopped = worker.s.status.wpos;
        assert!(stopped.distance(previous) > 1.0);
        assert_eq!(worker.coordinates.get(&worker.address), Some(previous));
        worker.advance_stop().unwrap();
        assert_eq!(
            worker.coordinates.get(&worker.address),
            Some(stopped),
            "Reset must not restore an earlier moving position and shift the work origin"
        );
        assert!(worker.reset_wait.is_some());
    }

    #[test]
    fn forced_stop_does_not_checkpoint_a_report_from_before_the_hold_request() {
        let (_sim, mut worker) = connected_worker();
        let previous = worker.s.status.wpos;
        worker
            .coordinates
            .record(&worker.address, previous)
            .unwrap();
        worker.s.job = true;
        worker
            .line("<Hold:0|MPos:14,23,1|WCO:0,0,0|FS:0,0>")
            .unwrap();
        worker.action(Action::Stop).unwrap();
        worker.action(Action::Stop).unwrap();
        assert_eq!(worker.coordinates.get(&worker.address), Some(previous));
        assert!(worker.reset_wait.is_some());
    }

    #[test]
    fn stop_reset_keeps_live_coordinates_even_when_checkpoint_disagrees() {
        let (_sim, mut worker) = connected_worker();
        let previous = worker.s.status.wpos;
        worker
            .coordinates
            .record(&worker.address, previous)
            .unwrap();
        worker.s.job = true;
        worker
            .line("<Run|MPos:14,23,1|WCO:0,0,0|FS:600,0>")
            .unwrap();
        worker.action(Action::Stop).unwrap();
        worker.action(Action::Stop).unwrap(); // Forced reset before a stopped report.
        worker.line("Grbl 4.1 [FluidNC reset]").unwrap();
        // Complete report/units/work-system initialization on the same connection.
        worker.queue.clear();
        worker.got_units = true;
        worker.selected_work_system = true;
        worker
            .line("<Idle|MPos:14,23,1|WCO:0,0,0|FS:0,0|Ov:100,100,100>")
            .unwrap();
        assert!(
            worker.recover_coordinates().unwrap(),
            "Stop must not re-enter coordinate restoration"
        );
        assert!(
            worker.queue.is_empty(),
            "Stop must not enqueue G10 to rewrite live offsets"
        );
        assert_eq!(
            worker.s.status.wpos,
            Point {
                x: 14.0,
                y: 23.0,
                z: 1.0
            }
        );
        assert_eq!(worker.coordinates.get(&worker.address), Some(previous));
    }

    #[test]
    fn stop_requires_a_report_newer_than_its_hold_request() {
        let sim = crate::simulator::Simulator::legacy().unwrap();
        let (_tx, rx) = mpsc::channel();
        let mut worker = Worker::new(
            sim.address.clone(),
            sim.http.clone(),
            rx,
            Arc::new(Mutex::new(Snapshot::default())),
        );
        worker.link = Some(Link::connect(&sim.address).unwrap());
        worker.s.connected = true;
        worker.s.job = true;
        worker.got_units = true;
        worker
            .s
            .status
            .update("<Hold:0|MPos:0,0,0|WCO:0,0,0|Ov:100,100,100>", false);
        worker.action(Action::Stop).unwrap();
        worker.advance_stop().unwrap();
        assert!(
            worker.reset_wait.is_none(),
            "A stale paused report cannot justify reset after Resume"
        );
        worker
            .line("<Hold:0|MPos:0,0,0|WCO:0,0,0|Ov:100,100,100>")
            .unwrap();
        worker.advance_stop().unwrap();
        assert!(worker.reset_wait.is_some());
    }
    #[test]
    fn tracing_preserves_cam_contents_when_initial_torch_speed_changes() {
        let (_tx, rx) = mpsc::channel();
        let mut worker = Worker::new(
            "127.0.0.1:1".into(),
            "http://127.0.0.1:1".into(),
            rx,
            Arc::new(Mutex::new(Snapshot::default())),
        );
        worker.s.connected = true;
        worker.s.initialized = true;
        worker.s.ready = true;
        worker
            .s
            .status
            .update("<Idle|MPos:0,0,0|WCO:0,0,0|Ov:100,100,100>", false);
        worker.s.acceleration = [Some(100.0); 2];
        worker.s.planner_blocks = Some(16);
        let original = "M3\nG1X10F60\nM5";
        let previous = gcode::parse(original, worker.s.options).unwrap();
        assert!(!previous.uploaded.contains("G4"));
        let uploaded = previous.uploaded.clone();
        worker.s.program = Some(Arc::new(previous));
        worker.s.options.initial_speed = 1.0;
        worker
            .action(Action::TraceHull {
                speed: 600.0,
                boosted: false,
            })
            .unwrap();
        assert_eq!(worker.s.program.as_ref().unwrap().uploaded, uploaded);
        assert!(worker.s.ready && !worker.need_upload);
    }
}
