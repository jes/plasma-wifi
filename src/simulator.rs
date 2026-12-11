//! Loopback-only FluidNC simulator for repeatable UI and protocol checks.
use crate::gcode::{self, ParseOptions, Point, Program};
use anyhow::{Context, Result};
use serde_json::json;
use std::{
    collections::{BTreeMap, VecDeque},
    io::{Read, Write},
    net::{TcpListener, TcpStream},
    sync::{Arc, Mutex},
    thread,
    time::{Duration, Instant},
};

pub const DEMO: &str = "(Plasma WiFi example: rounded plate and circular cutout)\nG21 G90 G17 G94\nG54\nG0 X10 Y10\nM3 S1\nG1 X80 Y10 F1200\nG3 X90 Y20 I0 J10\nG1 Y60\nG3 X80 Y70 I-10 J0\nG1 X20\nG3 X10 Y60 I0 J-10\nG1 Y10\nM5\nG0 X60 Y40\nM3 S1\nG3 X60 Y40 I-10 J0 F900\nM5\nG0 X0 Y0\nM30\n";

struct StreamMove {
    start: Point,
    target: Point,
    feed: f64,
    fraction: f64,
}

struct JogMove {
    target: Point,
    feed: f64,
    use_override: bool,
}

#[derive(Default)]
struct Machine {
    jog_override_supported: bool,
    jog_probe_error: Option<u8>,
    file: String,
    files: BTreeMap<String, Vec<u8>>,
    program: Option<Program>,
    running_file: String,
    probe_active: bool,
    stream: VecDeque<StreamMove>,
    block: usize,
    block_seconds: f64,
    position: Point,
    wco: Point,
    torch: bool,
    held: bool,
    program_hold: bool,
    pause_feedback: Option<String>,
    hold_until: Option<Instant>,
    alarm: Option<u8>,
    override_stopped: bool,
    feed: f64,
    rapid: f64,
    complete: bool,
    jogs: VecDeque<JogMove>,
    jog_velocity: f64,
    jog_cancelling: bool,
    jog_cancel_count: u64,
    modal: BTreeMap<usize, String>,
    inches: bool,
    modal_inches: bool,
    reboot_banner: bool,
    reject_offsets: bool,
    ignore_offsets: bool,
    reject_stream: bool,
    disconnect_generation: u64,
    pub commands: Vec<String>,
    report_count: u64,
    report_wco: Point,
    report_feed: f64,
    report_torch: bool,
}
impl Machine {
    fn velocity(&self) -> f64 {
        match self.state() {
            "Jog" => self.jog_velocity * 60.0,
            "Run" if !self.stream.is_empty() => self.stream.front().unwrap().feed * self.feed,
            "Run" => self
                .program
                .as_ref()
                .and_then(|p| p.blocks.get(self.block))
                .map_or(0.0, |block| {
                    let seconds = block.time.seconds(self.feed, self.rapid, 1.0);
                    if seconds > 0.0 {
                        block
                            .path
                            .windows(2)
                            .map(|points| points[0].distance(points[1]))
                            .sum::<f64>()
                            * 60.0
                            / seconds
                    } else {
                        0.0
                    }
                }),
            _ => 0.0,
        }
    }
    fn modal_report(&self) -> String {
        let defaults = [
            "G0", "G54", "G17", "G21", "G90", "G94", "M5", "M9", "T0", "F0", "S0",
        ];
        let words = defaults
            .iter()
            .enumerate()
            .map(|(index, default)| {
                if index == 3 {
                    if self.modal_inches { "G20" } else { "G21" }
                } else {
                    self.modal.get(&index).map_or(*default, String::as_str)
                }
            })
            .collect::<Vec<_>>()
            .join(" ");
        format!("[GC:{words}]\n")
    }
    fn update_modals(&mut self, command: &str) {
        let command = command.to_ascii_uppercase();
        for (start, letter) in command
            .char_indices()
            .filter(|(_, ch)| ch.is_ascii_alphabetic())
        {
            let value = &command[start + 1..];
            let end = value
                .find(|ch: char| ch.is_ascii_alphabetic())
                .unwrap_or(value.len());
            let Ok(mut value) = value[..end].trim().parse::<f64>() else {
                continue;
            };
            let index = match (letter, value) {
                ('G', 0.0..=3.0 | 80.0) => 0,
                ('G', 54.0..=59.3) => 1,
                ('G', 17.0..=19.0) => 2,
                ('G', 20.0 | 21.0) => {
                    self.modal_inches = value == 20.0;
                    3
                }
                ('G', 90.0 | 91.0) => 4,
                ('G', 93.0 | 94.0) => 5,
                ('M', 3.0..=5.0) => 6,
                ('M', 7.0..=9.0) => 7,
                ('T', _) => 8,
                ('F', _) => {
                    if self.modal_inches {
                        value *= 25.4;
                    }
                    9
                }
                ('S', _) => 10,
                _ => continue,
            };
            self.modal.insert(index, format!("{letter}{value}"));
        }
    }
    fn state(&self) -> &str {
        if self.alarm.is_some() {
            "Alarm"
        } else if self.held {
            if self.hold_until.is_some_and(|until| until > Instant::now()) {
                "Hold:1"
            } else {
                "Hold:0"
            }
        } else if !self.jogs.is_empty() {
            "Jog"
        } else if self.program.is_some() || !self.stream.is_empty() {
            "Run"
        } else {
            "Idle"
        }
    }
    fn status(&mut self, auto: bool) -> String {
        let periodic = self.report_count.is_multiple_of(10);
        self.report_count += 1;
        let wco = if periodic || auto && self.report_wco != self.wco {
            self.report_wco = self.wco;
            let scale = if self.inches { 25.4 } else { 1.0 };
            format!(
                "|WCO:{:.4},{:.4},{:.4}",
                self.wco.x / scale,
                self.wco.y / scale,
                self.wco.z / scale
            )
        } else {
            String::new()
        };
        let overrides = if periodic
            || auto && (self.report_feed != self.feed || self.report_torch != self.torch)
        {
            self.report_feed = self.feed;
            self.report_torch = self.torch;
            format!(
                "|Ov:{:.0},{:.0},100{}",
                self.feed * 100.0,
                self.rapid * 100.0,
                if self.torch { "|A:S" } else { "" }
            )
        } else {
            String::new()
        };
        let line = self
            .program
            .as_ref()
            .and_then(|p| p.blocks.get(self.block))
            .map(|b| format!("|Ln:{}", b.n))
            .unwrap_or_default();
        let file = if let Some(p) = &self.program {
            format!(
                "|SD:{:.2},/localfs/{}",
                self.block as f64 / p.blocks.len() as f64 * 100.0,
                self.running_file
            )
        } else {
            String::new()
        };
        let scale = if self.inches { 25.4 } else { 1.0 };
        let pins = if self.probe_active { "|Pn:P" } else { "" };
        format!(
            "<{}|MPos:{:.4},{:.4},{:.4}{wco}{line}|Bf:{},128|FS:{:.0},{}{overrides}{pins}{file}>\n",
            self.state(),
            (self.position.x + self.wco.x) / scale,
            (self.position.y + self.wco.y) / scale,
            (self.position.z + self.wco.z) / scale,
            16usize.saturating_sub(self.stream.len() + self.jogs.len()),
            self.velocity() / scale,
            if self.torch { 1 } else { 0 },
        )
    }
    fn tick(&mut self, dt: f64) {
        if self.held {
            return;
        }
        if !self.jogs.is_empty() {
            self.tick_jog(dt);
            return;
        }
        if let Some(motion) = self.stream.front_mut() {
            let length = motion.start.distance(motion.target);
            motion.fraction =
                (motion.fraction + dt * motion.feed * self.feed / 60.0 / length.max(1e-9)).min(1.0);
            self.position = motion.start.lerp(motion.target, motion.fraction);
            if motion.fraction >= 1.0 {
                self.stream.pop_front();
            }
            return;
        }
        let Some(p) = &self.program else {
            return;
        };
        let Some(block) = p.blocks.get(self.block) else {
            self.program = None;
            self.torch = false;
            self.complete = true;
            return;
        };
        if self.block_seconds == 0.0 {
            self.torch = block.torch;
        }
        let code = block.code.clone();
        let duration = block.time.seconds(self.feed, self.rapid, 1.0);
        self.block_seconds += dt;
        if !block.path.is_empty() {
            let t = if duration > 0.0 {
                (self.block_seconds / duration).min(1.0)
            } else {
                1.0
            };
            let f = t * (block.path.len() - 1) as f64;
            let i = (f.floor() as usize).min(block.path.len() - 1);
            self.position =
                block.path[i].lerp(block.path[(i + 1).min(block.path.len() - 1)], f - i as f64);
        }
        if self.block_seconds >= duration {
            if block.program_pause {
                self.held = true;
                self.hold_until = None;
                self.program_hold = true;
                self.pause_feedback = block.pause_message.clone();
            }
            // FluidNC synchronizes M2/M30 with physical completion, then
            // resets the override registers before ending the file.
            if code.split('M').skip(1).any(|word| {
                let value = word.split(|ch: char| ch.is_ascii_alphabetic()).next();
                matches!(value.and_then(|v| v.parse::<f64>().ok()), Some(2.0 | 30.0))
            }) {
                self.feed = 1.0;
                self.rapid = 1.0;
                self.program = None;
                self.torch = false;
                self.complete = true;
            }
            self.block += 1;
            self.block_seconds = 0.0;
        }
        self.update_modals(&code);
    }
    fn cancel_jog(&mut self) {
        if !self.jogs.is_empty() {
            self.jog_cancelling = true;
            self.jog_cancel_count += 1;
        }
    }
    fn tick_jog(&mut self, dt: f64) {
        let Some(first) = self.jogs.front() else {
            return;
        };
        let distance = self.position.distance(first.target);
        if distance < 1e-9 {
            self.position = first.target;
            self.jogs.pop_front();
            if self.jogs.is_empty() {
                self.jog_velocity = 0.0;
                self.jog_cancelling = false;
            }
            return;
        }
        let dx = (first.target.x - self.position.x) / distance;
        let dy = (first.target.y - self.position.y) / distance;
        let dz = (first.target.z - self.position.z) / distance;
        // Match the configured axis acceleration and maximum rate. Look ahead
        // through buffered collinear jog packets.
        let limiting_component = dx.abs().max(dy.abs()).max(dz.abs());
        let acceleration = 100.0 / limiting_component;
        let mut remaining = distance;
        let mut previous = first.target;
        for motion in self.jogs.iter().skip(1) {
            remaining += previous.distance(motion.target);
            previous = motion.target;
        }
        let desired = if self.jog_cancelling {
            0.0
        } else {
            (first.feed * if first.use_override { self.feed } else { 1.0 } / 60.0)
                .min(50.0 / limiting_component)
                .min((2.0 * acceleration * remaining).sqrt())
        };
        let next = if desired > self.jog_velocity {
            (self.jog_velocity + acceleration * dt).min(desired)
        } else {
            (self.jog_velocity - acceleration * dt).max(desired)
        };
        let mut travel = (self.jog_velocity + next) * 0.5 * dt;
        self.jog_velocity = next;
        while let Some(motion) = self.jogs.front() {
            let distance = self.position.distance(motion.target);
            if distance > travel + 1e-9 {
                self.position = self.position.lerp(motion.target, travel / distance);
                break;
            }
            self.position = motion.target;
            self.jogs.pop_front();
            travel = (travel - distance).max(0.0);
        }
        if self.jogs.is_empty() || self.jog_cancelling && self.jog_velocity <= 1e-9 {
            self.jogs.clear();
            self.jog_velocity = 0.0;
            self.jog_cancelling = false;
        }
    }
    fn command(&mut self, command: &str) -> String {
        self.commands.push(command.into());
        if command == "$X" {
            self.alarm = None;
            return "ok\n".into();
        }
        if command == "$report_inches" {
            return format!("$/report_inches={}\nok\n", self.inches);
        }
        if command == "$Report/Inches" {
            if self.program.is_some() || self.held {
                return "error:8\n".into();
            }
            return format!("$13={}\nok\n", self.inches as u8);
        }
        if command == "$I" {
            return "[VER:4.1:FluidNC v4.1.1 (simulator)]\nok\n".into();
        }
        if command == "$#" {
            let scale = if self.inches { 25.4 } else { 1.0 };
            return format!(
                "[G54:{:.4},{:.4},{:.4}]\nok\n",
                self.wco.x / scale,
                self.wco.y / scale,
                self.wco.z / scale
            );
        }
        if command == "$G" {
            return self.modal_report() + "ok\n";
        }
        if command == "$use_line_numbers" {
            return "$/use_line_numbers=true\nok\n".into();
        }
        if command == "$planner_blocks" {
            return "$/planner_blocks=16\nok\n".into();
        }
        if command.starts_with("$axes/") && command.ends_with("/acceleration_mm_per_sec2") {
            return format!("$/{}=100\nok\n", command.trim_start_matches('$'));
        }
        if command.starts_with("$axes/") {
            return format!("$/{}=3000\nok\n", command.trim_start_matches('$'));
        }
        if let Some(name) = command.strip_prefix("$LocalFS/Run=") {
            let file = if name == "plasma.nc" {
                self.file.as_str()
            } else if let Some(file) = self
                .files
                .get(name)
                .and_then(|bytes| std::str::from_utf8(bytes).ok())
            {
                file
            } else {
                return "error:20\n".into();
            };
            match gcode::parse(
                file,
                ParseOptions {
                    start: self.position,
                    wco: self.wco,
                    ..Default::default()
                },
            ) {
                Ok(p) => {
                    self.program = Some(p);
                    self.running_file = name.into();
                    self.block = 0;
                    self.block_seconds = 0.0;
                    self.complete = false;
                    self.program_hold = false;
                    self.pause_feedback = None;
                    return String::new();
                }
                Err(_) => return "error:20\n".into(),
            }
        }
        if command == "G21G90G94G54M5" {
            self.torch = false;
        }
        if command.starts_with("G21G90G94G53G0Z") || command.starts_with("G21G90G94G53G1X") {
            if self.state() != "Idle" {
                return "error:8\n".into();
            }
            let start = self.position;
            let target = Point {
                x: word(command, 'X').map_or(start.x, |x| x - self.wco.x),
                y: word(command, 'Y').map_or(start.y, |y| y - self.wco.y),
                z: word(command, 'Z').map_or(start.z, |z| z - self.wco.z),
            };
            if target.z > start.z {
                self.probe_active = false;
            }
            self.stream.push_back(StreamMove {
                start,
                target,
                feed: word(command, 'F').unwrap_or(1000.0),
                fraction: 0.0,
            });
            self.update_modals(command);
            return "ok\n".into();
        }
        if command.starts_with("G21G90G94G38.2Z") {
            if self.state() != "Idle" || self.torch || self.probe_active {
                return "error:8\n".into();
            }
            let surface =
                0.6 * (self.position.x / 60.0).sin() + 0.4 * (self.position.y / 50.0).sin();
            let target = word(command, 'Z').unwrap();
            let hit = target <= surface && surface <= self.position.z;
            self.position.z = if hit { surface } else { target };
            self.probe_active = hit;
            let scale = if self.inches { 25.4 } else { 1.0 };
            return format!(
                "[PRB:{:.4},{:.4},{:.4}:{}]\nok\n",
                (self.position.x + self.wco.x) / scale,
                (self.position.y + self.wco.y) / scale,
                (self.position.z + self.wco.z) / scale,
                u8::from(hit)
            );
        }
        // FluidNC validates an explicit motion word even without axis words.
        // In particular, a bare G2/G3 cannot be used to restore an arc mode.
        if !command.starts_with('$') {
            let motion = command
                .match_indices('G')
                .filter_map(|(index, _)| word(&command[index..], 'G'))
                .find(|g| matches!(*g, 0.0 | 1.0 | 2.0 | 3.0));
            if motion.is_some_and(|g| g != 0.0) {
                let feed = word(command, 'F')
                    .or_else(|| self.modal.get(&9).and_then(|s| word(s, 'F')))
                    .unwrap_or(0.0);
                if feed == 0.0 {
                    return "error:22\n".into();
                }
                if matches!(motion, Some(2.0 | 3.0))
                    && !['X', 'Y', 'Z'].iter().any(|axis| command.contains(*axis))
                {
                    return "error:26\n".into();
                }
            }
        }
        if command.starts_with("G21G90G94G1") {
            if self.reject_stream {
                return "error:20\n".into();
            }
            if self.program.is_some() || self.held || self.alarm.is_some() {
                return "error:8\n".into();
            }
            let start = self
                .stream
                .back()
                .map_or(self.position, |motion| motion.target);
            let target = Point {
                x: word(command, 'X').unwrap_or(start.x),
                y: word(command, 'Y').unwrap_or(start.y),
                z: start.z,
            };
            self.stream.push_back(StreamMove {
                start,
                target,
                feed: word(command, 'F').unwrap_or(600.0),
                fraction: 0.0,
            });
        }
        if command.starts_with("$J=") {
            if command == crate::jog_override::PROBE
                && let Some(error) = self.jog_probe_error
            {
                return format!("error:{error}\n");
            }
            if let Some(value) = word(command, 'P') {
                if !self.jog_override_supported {
                    return "error:36\n".into();
                }
                if value != 0.0 && value != 1.0 {
                    return "error:3\n".into();
                }
            }
            if self.program.is_some() || self.held {
                return "error:8\n".into();
            }
            if self.alarm.is_some() {
                return "error:9\n".into();
            }
            // Enqueue a destination without changing the physical position.
            // Jog cancellation decelerates along this path, then drops its tail.
            if self.jog_cancelling {
                return "ok\n".into();
            }
            let start = self
                .jogs
                .back()
                .map_or(self.position, |motion| motion.target);
            let coordinate = |axis, value| {
                word(command, axis).map_or(value, |v| {
                    if command.contains("G90") {
                        v
                    } else {
                        value + v
                    }
                })
            };
            let target = Point {
                x: coordinate('X', start.x),
                y: coordinate('Y', start.y),
                z: coordinate('Z', start.z),
            };
            if start.distance(target) > 1e-9 {
                self.jogs.push_back(JogMove {
                    target,
                    feed: word(command, 'F').unwrap_or(600.0),
                    use_override: word(command, 'P') == Some(1.0),
                });
            }
        }
        if command == "G21" || command == "G21G54" {
            self.modal_inches = false;
        }
        if command == "G20" {
            self.modal_inches = true;
        }
        if command.starts_with("G10L20P1") {
            if self.reject_offsets {
                return "error:20\n".into();
            }
            if self.ignore_offsets {
                return "ok\n".into();
            }
            let scale = if self.modal_inches { 25.4 } else { 1.0 };
            if let Some(value) = word(command, 'X') {
                let value = value * scale;
                self.wco.x += self.position.x - value;
                self.position.x = value;
            }
            if let Some(value) = word(command, 'Y') {
                let value = value * scale;
                self.wco.y += self.position.y - value;
                self.position.y = value;
            }
            if let Some(value) = word(command, 'Z') {
                let value = value * scale;
                self.wco.z += self.position.z - value;
                self.position.z = value;
            }
        }
        if !command.starts_with('$') && !command.starts_with("G10") {
            self.update_modals(command);
        }
        "ok\n".into()
    }
}
fn word(s: &str, letter: char) -> Option<f64> {
    let rest = s.split_once(letter)?.1;
    let number: String = rest
        .chars()
        .take_while(|c| c.is_ascii_digit() || matches!(c, '.' | '+' | '-'))
        .collect();
    number.parse().ok()
}

pub struct Simulator {
    pub address: String,
    pub http: String,
    #[cfg(test)]
    machine: Arc<Mutex<Machine>>,
}
impl Simulator {
    pub fn start() -> Result<Self> {
        Self::start_with_jog_override(true)
    }
    #[cfg(test)]
    pub fn legacy() -> Result<Self> {
        Self::start_with_jog_override(false)
    }
    fn start_with_jog_override(jog_override_supported: bool) -> Result<Self> {
        let telnet = TcpListener::bind("127.0.0.1:0")?;
        let http = TcpListener::bind("127.0.0.1:0")?;
        let address = telnet.local_addr()?.to_string();
        let http_url = format!("http://{}", http.local_addr()?);
        let machine = Arc::new(Mutex::new(Machine {
            jog_override_supported,
            feed: 1.0,
            rapid: 1.0,
            files: BTreeMap::from([(
                "config.yaml".into(),
                include_bytes!("../config.yaml").to_vec(),
            )]),
            ..Default::default()
        }));
        let state = machine.clone();
        thread::spawn(move || {
            let mut last = Instant::now();
            loop {
                let now = Instant::now();
                state
                    .lock()
                    .unwrap()
                    .tick(now.duration_since(last).as_secs_f64());
                last = now;
                thread::sleep(Duration::from_millis(10));
            }
        });
        let state = machine.clone();
        thread::spawn(move || {
            for stream in telnet.incoming().flatten() {
                let state = state.clone();
                thread::spawn(move || {
                    let _ = telnet_client(stream, state);
                });
            }
        });
        let state = machine.clone();
        thread::spawn(move || {
            for stream in http.incoming().flatten() {
                let state = state.clone();
                thread::spawn(move || {
                    let _ = http_client(stream, state);
                });
            }
        });
        Ok(Self {
            address,
            http: http_url,
            #[cfg(test)]
            machine,
        })
    }
    #[cfg(test)]
    pub fn disconnect(&self) {
        self.machine.lock().unwrap().disconnect_generation += 1;
    }
    #[cfg(test)]
    pub fn commands(&self) -> Vec<String> {
        self.machine.lock().unwrap().commands.clone()
    }
    #[cfg(test)]
    fn reboot(&self, close_connection: bool) {
        let mut m = self.machine.lock().unwrap();
        // Firmware keeps G54 in NVS but resets its step counters on power-up.
        m.position = Point {
            x: -m.wco.x,
            y: -m.wco.y,
            z: -m.wco.z,
        };
        m.modal_inches = false;
        m.program = None;
        m.torch = false;
        m.held = false;
        m.jogs.clear();
        m.jog_velocity = 0.0;
        m.jog_cancelling = false;
        m.stream.clear();
        m.report_count = 0;
        if close_connection {
            m.disconnect_generation += 1;
        } else {
            m.reboot_banner = true;
        }
    }
}
fn telnet_client(mut stream: TcpStream, state: Arc<Mutex<Machine>>) -> Result<()> {
    stream.set_read_timeout(Some(Duration::from_millis(20)))?;
    stream.set_write_timeout(Some(Duration::from_secs(1)))?;
    let generation = {
        let mut m = state.lock().unwrap();
        m.report_count = 0;
        m.disconnect_generation
    };
    stream.write_all(b"Grbl 4.1 [FluidNC v4.1.1 simulator]\n")?;
    let mut buffer = [0u8; 2048];
    let mut line = Vec::new();
    let mut interval = None;
    let mut last_report = Instant::now();
    let mut last_report_state = String::new();
    let mut last_modal = String::new();
    let mut run_pending = false;
    let mut full_report = false;
    loop {
        {
            let mut m = state.lock().unwrap();
            if m.disconnect_generation != generation {
                return Ok(());
            }
            if m.reboot_banner {
                m.reboot_banner = false;
                interval = None;
                stream.write_all(b"Grbl 4.1 [FluidNC v4.1.1 simulator]\n")?;
            }
            if run_pending && let Some(message) = m.pause_feedback.take() {
                writeln!(stream, "[MSG:INFO: MSG,{message}]")?;
            }
            // FluidNC auto-reports periodically during motion, but in Idle only
            // reports changes. Explicit ? queries still produce sparse reports.
            if interval.is_some_and(|interval| {
                full_report
                    || m.report_wco != m.wco
                    || m.report_feed != m.feed
                    || m.report_torch != m.torch
                    || m.state() != last_report_state
                    || matches!(m.state(), "Run" | "Jog" | "Hold:1")
                        && last_report.elapsed() >= interval
            }) {
                if full_report {
                    m.report_count = 0;
                    full_report = false;
                }
                stream.write_all(m.status(interval.is_some()).as_bytes())?;
                last_report_state = m.state().into();
                last_report = Instant::now();
            }
            if interval.is_some() {
                let modal = m.modal_report();
                if modal != last_modal {
                    stream.write_all(modal.as_bytes())?;
                    last_modal = modal;
                }
            }
            if m.complete && run_pending {
                stream.write_all(b"ok\n")?;
                m.complete = false;
                run_pending = false;
            }
        }
        let count = match stream.read(&mut buffer) {
            Ok(0) => return Ok(()),
            Ok(n) => n,
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) =>
            {
                continue;
            }
            Err(e) => return Err(e.into()),
        };
        for &byte in &buffer[..count] {
            let mut m = state.lock().unwrap();
            if run_pending && let Some(message) = m.pause_feedback.take() {
                writeln!(stream, "[MSG:INFO: MSG,{message}]")?;
            }
            match byte {
                b'?' => stream.write_all(m.status(interval.is_some()).as_bytes())?,
                b'!' => {
                    if matches!(m.state(), "Run" | "Jog") {
                        m.held = true;
                        m.hold_until = Some(Instant::now() + Duration::from_millis(100));
                    }
                }
                b'~' => {
                    m.held = false;
                    m.program_hold = false;
                }
                0x9e => {
                    if m.held {
                        m.override_stopped = !m.override_stopped;
                        let block = if m.program_hold { m.block - 1 } else { m.block };
                        m.torch = !m.override_stopped
                            && m.program
                                .as_ref()
                                .and_then(|p| p.blocks.get(block))
                                .is_some_and(|b| b.torch);
                    }
                }
                0x18 => {
                    run_pending = false;
                    let abort = matches!(m.state(), "Run" | "Jog" | "Hold:1");
                    if abort {
                        m.alarm = Some(3);
                    }
                    m.program = None;
                    m.stream.clear();
                    m.held = false;
                    m.program_hold = false;
                    m.pause_feedback = None;
                    m.torch = false;
                    m.override_stopped = false;
                    m.probe_active = false;
                    m.jogs.clear();
                    m.jog_velocity = 0.0;
                    m.jog_cancelling = false;
                    m.feed = 1.0;
                    m.modal.clear();
                    m.modal_inches = false;
                    line.clear();
                    interval = None;
                    m.report_count = 0;
                    stream.write_all(b"Grbl 4.1 [FluidNC v4.1.1 simulator]\n")?;
                    if abort {
                        stream.write_all(b"ALARM:3\n")?;
                    }
                }
                0x85 => m.cancel_jog(),
                0x90 => m.feed = 1.0,
                0x91 => m.feed = (m.feed + 0.1).min(2.0),
                0x92 => m.feed = (m.feed - 0.1).max(0.1),
                0x93 => m.feed = (m.feed + 0.01).min(2.0),
                0x94 => m.feed = (m.feed - 0.01).max(0.1),
                0x99 => {}
                b'\n' => {
                    let command = String::from_utf8_lossy(&line).trim().to_owned();
                    line.clear();
                    if let Some(value) = command
                        .strip_prefix("$Report/Interval=")
                        .and_then(|v| v.parse::<u64>().ok())
                    {
                        interval = (value > 0).then(|| Duration::from_millis(value));
                        full_report = value > 0;
                    }
                    let reply = m.command(&command);
                    if command.starts_with("$LocalFS/Run=") && reply.is_empty() {
                        run_pending = true;
                    }
                    stream.write_all(reply.as_bytes())?;
                }
                b'\r' => {}
                _ => line.push(byte),
            }
        }
    }
}
fn http_client(mut stream: TcpStream, state: Arc<Mutex<Machine>>) -> Result<()> {
    stream.set_read_timeout(Some(Duration::from_secs(3)))?;
    let mut data = Vec::new();
    let mut buffer = [0u8; 4096];
    let header_end;
    loop {
        let n = stream.read(&mut buffer)?;
        if n == 0 {
            return Ok(());
        }
        data.extend_from_slice(&buffer[..n]);
        if let Some(i) = data.windows(4).position(|v| v == b"\r\n\r\n") {
            header_end = i + 4;
            break;
        }
        anyhow::ensure!(data.len() < 65536, "Headers too large");
    }
    let header = String::from_utf8_lossy(&data[..header_end]).into_owned();
    let length = header
        .lines()
        .find_map(|l| {
            let (k, v) = l.split_once(':')?;
            if k.eq_ignore_ascii_case("content-length") {
                v.trim().parse::<usize>().ok()
            } else {
                None
            }
        })
        .unwrap_or(0);
    anyhow::ensure!(length < 16 * 1024 * 1024, "Body too large");
    while data.len() < header_end + length {
        let n = stream.read(&mut buffer)?;
        if n == 0 {
            return Ok(());
        }
        data.extend_from_slice(&buffer[..n]);
    }
    let request = header.lines().next().context("Request line missing")?;
    let mut parts = request.split_whitespace();
    let method = parts.next().unwrap_or("");
    let path = parts.next().unwrap_or("");
    let mut m = state.lock().unwrap();
    let (code, content, body) = if path == "/sim/status" {
        (200,"application/json",serde_json::to_vec(&json!({"state":m.state(),"x":m.position.x,"y":m.position.y,"z":m.position.z,"mpos_z":m.position.z+m.wco.z,"mpos_x":m.position.x+m.wco.x,"mpos_y":m.position.y+m.wco.y,"torch":m.torch,"feed_override":m.feed,"velocity":m.velocity(),"jog_cancel_count":m.jog_cancel_count,"jog_queued":m.jogs.len(),"jog_cancelling":m.jog_cancelling,"alarm":m.alarm,"commands":m.commands,"file":m.file})).unwrap())
    } else if path == "/sim/disconnect" && method == "POST" {
        m.disconnect_generation += 1;
        (200, "application/json", b"{}".to_vec())
    } else if method == "POST" && path.starts_with("/files") {
        let boundary = header
            .lines()
            .find_map(|l| l.split_once("boundary=").map(|p| p.1.trim()))
            .context("Missing multipart boundary")?;
        let body = &data[header_end..];
        let start = body
            .windows(4)
            .position(|v| v == b"\r\n\r\n")
            .context("No multipart file")?
            + 4;
        let marker = format!("\r\n--{boundary}");
        let end = body[start..]
            .windows(marker.len())
            .position(|v| v == marker.as_bytes())
            .context("No multipart terminator")?
            + start;
        let disposition = std::str::from_utf8(&body[..start])?;
        let name = disposition
            .split("filename=\"")
            .nth(1)
            .and_then(|s| s.split('"').next())
            .context("Missing multipart filename")?;
        let bytes = body[start..end].to_vec();
        if name == "plasma.nc" {
            m.file = String::from_utf8(bytes)?;
        } else {
            m.files.insert(name.into(), bytes);
        }
        (200, "application/json", listing(&m))
    } else if path.starts_with("/files") {
        if path.contains("action=delete") {
            let url = url::Url::parse(&format!("http://sim{path}"))?;
            if let Some((_, name)) = url.query_pairs().find(|(key, _)| key == "filename") {
                if name == "plasma.nc" {
                    m.file.clear();
                } else {
                    m.files.remove(name.as_ref());
                }
            }
        }
        (200, "application/json", listing(&m))
    } else if path == "/localfs/plasma.nc" {
        (200, "application/octet-stream", m.file.as_bytes().to_vec())
    } else if let Some(bytes) = m.files.iter().find_map(|(name, bytes)| {
        let mut url = url::Url::parse("http://sim/localfs/").unwrap();
        url.path_segments_mut().unwrap().pop_if_empty().push(name);
        (url.path() == path).then_some(bytes.clone())
    }) {
        (200, "application/octet-stream", bytes)
    } else {
        (404, "text/plain", b"Not found".to_vec())
    };
    stream.write_all(format!("HTTP/1.1 {code} OK\r\nContent-Type: {content}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",body.len()).as_bytes())?;
    stream.write_all(&body)?;
    Ok(())
}
fn listing(m: &Machine) -> Vec<u8> {
    let mut files: Vec<_> = m
        .files
        .iter()
        .map(|(name, bytes)| json!({"name":name,"size":bytes.len()}))
        .collect();
    if !m.file.is_empty() {
        files.push(json!({"name":"plasma.nc","size":m.file.len()}));
    }
    let used = m.file.len() + m.files.values().map(Vec::len).sum::<usize>();
    serde_json::to_vec(
        &json!({"files":files,"total":"1.00 MB","used":format!("{used} B"),"status":"Ok"}),
    )
    .unwrap()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        controller::{Action, Controller, Snapshot},
        protocol,
    };
    #[test]
    fn simulated_jog_cancel_brakes_immediately_and_discards_the_distant_target() {
        let mut machine = Machine {
            feed: 1.9,
            ..Default::default()
        };
        machine.command("$J=G21G90X100Y0F600");
        assert_eq!(
            machine.position.x, 0.0,
            "Accepting a jog must not teleport the head"
        );
        for _ in 0..100 {
            machine.tick(0.002);
        }
        assert!((machine.jog_velocity - 10.0).abs() < 1e-9);
        let released = machine.position.x;
        machine.cancel_jog();
        machine.tick(0.002);
        assert!(
            machine.jog_velocity < 10.0,
            "The first tick after cancel must decelerate"
        );
        for _ in 0..100 {
            machine.tick(0.002);
        }
        assert_eq!(machine.state(), "Idle");
        assert!(machine.jogs.is_empty());
        assert!((machine.position.x - released - 0.5).abs() < 0.01);
        let stopped = machine.position;
        for _ in 0..500 {
            machine.tick(0.002);
        }
        assert_eq!(machine.position, stopped);
    }

    #[test]
    fn held_release_stops_a_large_increment_without_resuming_it() {
        for speed in [600.0, 2400.0] {
            let sim = Simulator::legacy().unwrap();
            let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
            wait(&controller, |s| s.initialized && s.can_jog());
            controller.send(Action::JogInput {
                directions: [1, 0, 0],
                presses: [1, 0, 0],
                speed,
                step: 100.0,
                boosted: false,
            });
            let holding = Instant::now();
            while holding.elapsed() < Duration::from_millis(450) {
                controller.send(Action::JogInput {
                    directions: [1, 0, 0],
                    presses: [0, 0, 0],
                    speed,
                    step: 100.0,
                    boosted: false,
                });
                thread::sleep(Duration::from_millis(20));
            }
            let (position, before_cancel) = {
                let m = sim.machine.lock().unwrap();
                (m.position, m.jog_cancel_count)
            };
            let released = Instant::now();
            controller.send(Action::JogInput {
                directions: [0, 0, 0],
                presses: [0, 0, 0],
                speed,
                step: 100.0,
                boosted: false,
            });
            while sim.machine.lock().unwrap().jog_cancel_count == before_cancel {
                assert!(
                    released.elapsed() < Duration::from_millis(200),
                    "Release did not send immediate cancel"
                );
                thread::sleep(Duration::from_millis(2));
            }
            wait(&controller, |s| s.status.idle() && !s.jog_restarting);
            assert!(released.elapsed() < Duration::from_secs(1));
            let stopped = sim.machine.lock().unwrap().position;
            let velocity = speed / 60.0;
            assert!(stopped.x - position.x < velocity * velocity / 200.0 + velocity * 0.2 + 0.1);
            thread::sleep(Duration::from_millis(300));
            let machine = sim.machine.lock().unwrap();
            assert_eq!(machine.position, stopped);
            assert_eq!(machine.state(), "Idle");
            assert!(machine.jogs.is_empty());
        }
    }

    #[test]
    fn readouts_follow_auto_modal_reports_and_realtime_feed() {
        let sim = Simulator::legacy().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| s.initialized && s.modal.contains("G90"));
        let queries = sim
            .machine
            .lock()
            .unwrap()
            .commands
            .iter()
            .filter(|c| *c == "$G")
            .count();
        sim.machine.lock().unwrap().update_modals("G20G91");
        wait(&controller, |s| {
            s.modal.contains("G20") && s.modal.contains("G91")
        });
        assert_eq!(
            sim.machine
                .lock()
                .unwrap()
                .commands
                .iter()
                .filter(|c| *c == "$G")
                .count(),
            queries
        );
        controller.send(Action::Console("G21G90".into()));
        wait(&controller, |s| {
            s.options.initial_mm && s.options.initial_absolute
        });
        controller.send(Action::Load {
            name: "readouts.nc".into(),
            text: "G21G90\nM3S1\nG1X100F600\nM5\n".into(),
        });
        wait(&controller, |s| s.can_run());
        controller.send(Action::Run);
        wait(&controller, |s| {
            s.job && s.status.feed == 600.0 && s.modal.contains("G1 ")
        });
        controller.send(Action::Feed(0x91));
        wait(&controller, |s| s.status.feed == 660.0);
        controller.send(Action::Pause);
        wait(&controller, |s| {
            s.status.held() && s.status.feed == 0.0 && !s.status.torch
        });
        controller.send(Action::Stop);
        wait(&controller, |s| !s.job && s.status.idle());
    }
    #[track_caller]
    fn wait(controller: &Controller, condition: impl Fn(&Snapshot) -> bool) -> Snapshot {
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            let s = controller.snapshot();
            if condition(&s) {
                return s;
            }
            assert!(
                Instant::now() < deadline,
                "Timed out: state={} phase={} error={:?} upload={} initialized={} feed={} feed_pending={} jog_support={:?}",
                s.status.state,
                s.phase,
                s.error,
                s.upload,
                s.initialized,
                s.status.feed_override,
                s.feed_override_pending,
                s.jog_override_supported
            );
            thread::sleep(Duration::from_millis(20));
        }
    }

    #[test]
    fn repeated_jobs_restore_the_latest_user_feed_after_m2_and_m30() {
        for end in ["M2", "M30"] {
            let sim = Simulator::start().unwrap();
            let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
            wait(&controller, |s| {
                s.initialized && s.jog_override_supported == Some(true)
            });
            for _ in 0..5 {
                controller.send(Action::Feed(0x92));
            }
            controller.send(Action::Load {
                name: "repeat.nc".into(),
                text: format!("G21G91G94\nG1X5F600\n{end}\n"),
            });
            let ready = wait(&controller, |s| s.can_run());
            assert_eq!(ready.status.feed_override, 0.5);
            controller.send(Action::Run);
            let running = wait(&controller, |s| s.job && s.status.state == "Run");
            assert_eq!(running.status.feed_override, 0.5);
            // A change made during the first job must become the next job's setting.
            controller.send(Action::Feed(0x92));
            wait(&controller, |s| s.job && s.status.feed_override == 0.4);
            let done = wait(&controller, |s| !s.job && s.progress == 1.0 && s.can_run());
            assert_eq!(done.status.feed_override, 0.4, "{end}");
            assert!((sim.machine.lock().unwrap().feed - 0.4).abs() < 0.001);
            controller.send(Action::Run);
            let second = wait(&controller, |s| s.job && s.status.state == "Run");
            assert_eq!(second.status.feed_override, 0.4, "{end}");
            let done = wait(&controller, |s| !s.job && s.progress == 1.0 && s.can_run());
            assert_eq!(done.status.feed_override, 0.4, "{end}");
        }
    }

    #[test]
    fn user_feed_survives_stop_and_reconnect_without_a_borrowed_jog_override() {
        let sim = Simulator::start().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| {
            s.initialized && s.jog_override_supported == Some(true)
        });
        for _ in 0..5 {
            controller.send(Action::Feed(0x92));
        }
        wait(&controller, |s| {
            s.status.feed_override == 0.5 && !s.feed_override_pending
        });
        let banners = controller
            .snapshot()
            .console
            .iter()
            .filter(|line| line.starts_with("Grbl "))
            .count();
        controller.send(Action::Stop);
        wait(&controller, |s| {
            s.console
                .iter()
                .filter(|line| line.starts_with("Grbl "))
                .count()
                > banners
        });
        let stopped = wait(&controller, |s| s.initialized && !s.feed_override_pending);
        assert_eq!(stopped.status.feed_override, 0.5);
        sim.disconnect();
        wait(&controller, |s| !s.connected);
        sim.machine.lock().unwrap().feed = 1.0;
        let reconnected = wait(&controller, |s| s.initialized && !s.feed_override_pending);
        assert_eq!(reconnected.status.feed_override, 0.5);
    }
    struct CheckpointFile(std::path::PathBuf);
    impl CheckpointFile {
        fn new() -> Self {
            static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
            let id = NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            Self(std::env::temp_dir().join(format!(
                "plasma-wifi-{}-{id}/coordinates.json",
                std::process::id()
            )))
        }
        fn start(&self, sim: &Simulator) -> Controller {
            Controller::start(sim.address.clone(), sim.http.clone(), Some(self.0.clone()))
        }
        fn saved(&self, sim: &Simulator) -> Option<Point> {
            crate::coordinates::Coordinates::load(self.0.clone())
                .ok()?
                .get(&sim.address)
        }
    }
    impl Drop for CheckpointFile {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(self.0.parent().unwrap());
        }
    }
    fn seed_position(sim: &Simulator) -> Point {
        let mut m = sim.machine.lock().unwrap();
        m.position = Point {
            x: 81.25,
            y: -32.5,
            z: 7.125,
        };
        m.wco = Point {
            x: 10.0,
            y: 20.0,
            z: 3.0,
        };
        m.position
    }
    fn restored(controller: &Controller, target: Point) -> Snapshot {
        wait(controller, |s| {
            s.initialized && s.status.position_known && s.status.wpos.distance(target) < 0.004
        })
    }
    #[test]
    fn coordinates_survive_every_app_and_firmware_restart_combination() {
        for (restart_app, reboot) in [(true, false), (true, true), (false, true), (false, false)] {
            let sim = Simulator::legacy().unwrap();
            let checkpoint = CheckpointFile::new();
            let target = seed_position(&sim);
            let controller = checkpoint.start(&sim);
            restored(&controller, target);
            // Simulate an origin edit followed by a jog: the saved current work
            // position must track both, rather than just remembering the origin.
            controller.send(Action::SetCoordinate {
                axis: 'X',
                value: 12.0,
            });
            wait(&controller, |s| {
                s.status.position_known && (s.status.wpos.x - 12.0).abs() < 0.001
            });
            controller.send(Action::Jog {
                step: 1.0,
                x: 1.0,
                y: 0.0,
                speed: 600.0,
            });
            wait(&controller, |s| s.status.state == "Jog");
            controller.send(Action::CancelJog);
            let target = wait(&controller, |s| s.status.idle()).status.wpos;
            // Snapshot publication follows the durable checkpoint write.
            assert!(checkpoint.saved(&sim).unwrap().distance(target) < 1e-9);
            let baseline = sim.commands().len();
            let controller = if restart_app {
                drop(controller);
                if reboot {
                    sim.reboot(true);
                }
                checkpoint.start(&sim)
            } else {
                if reboot {
                    sim.reboot(true);
                } else {
                    sim.disconnect();
                }
                wait(&controller, |s| !s.connected);
                controller
            };
            let expected_machine = {
                let m = sim.machine.lock().unwrap();
                Point {
                    x: m.position.x + m.wco.x,
                    y: m.position.y + m.wco.y,
                    z: m.position.z + m.wco.z,
                }
            };
            let s = restored(&controller, target);
            assert!(
                s.status.mpos.distance(expected_machine) < 0.004,
                "Restoring must not move the machine"
            );
            assert!(s.error.is_none(), "{:?}", s.error);
            let commands = sim.commands();
            let writes = commands[baseline..]
                .iter()
                .filter(|c| c.starts_with("G10"))
                .count();
            assert_eq!(writes, usize::from(reboot));
            assert!(!commands[baseline..].iter().any(|c| (c.starts_with("$J=")
                && c.as_str() != crate::jog_override::PROBE)
                || c.starts_with("$LocalFS/Run=")
                || c.starts_with("G0")
                || c.starts_with("G1") && !c.starts_with("G10")));
            // Repeat the reboot after a restoration to catch checkpoint drift.
            sim.reboot(true);
            wait(&controller, |s| !s.connected);
            restored(&controller, target);
        }
    }
    #[test]
    fn reset_banner_on_existing_link_uses_live_coordinates_without_restoring_checkpoint() {
        let sim = Simulator::legacy().unwrap();
        let checkpoint = CheckpointFile::new();
        let target = seed_position(&sim);
        let controller = checkpoint.start(&sim);
        restored(&controller, target);
        let count = sim.commands().len();
        sim.reboot(false);
        let s = wait(&controller, |s| {
            s.initialized
                && s.status.position_known
                && s.status.mpos.distance(Point::default()) < 0.001
        });
        assert!(!sim.commands()[count..].iter().any(|c| c.starts_with("G10")));
        let live = sim.machine.lock().unwrap().position;
        assert!(s.status.wpos.distance(live) < 0.001);
        assert!(s.status.wpos.distance(target) > 1.0);
        assert!(checkpoint.saved(&sim).unwrap().distance(live) < 0.001);
    }
    #[test]
    fn restoration_with_sparse_idle_reports_enables_jogging_without_stop() {
        let sim = Simulator::legacy().unwrap();
        let checkpoint = CheckpointFile::new();
        let target = seed_position(&sim);
        let controller = checkpoint.start(&sim);
        restored(&controller, target);
        drop(controller);
        sim.reboot(true);
        let baseline = sim.commands().len();
        let controller = checkpoint.start(&sim);
        let s = restored(&controller, target);
        assert!(s.can_jog() && s.error.is_none());
        assert_ne!(s.phase, "Restoring work coordinates…");
        assert_eq!(
            sim.commands()[baseline..]
                .iter()
                .filter(|c| c.starts_with("G10"))
                .count(),
            1
        );
        assert!(s.status.mpos.distance(Point::default()) < 0.001);
    }
    #[test]
    fn inch_reports_and_modal_units_survive_coordinate_restoration() {
        let sim = Simulator::legacy().unwrap();
        let checkpoint = CheckpointFile::new();
        let target = seed_position(&sim);
        let controller = checkpoint.start(&sim);
        restored(&controller, target);
        drop(controller);
        sim.reboot(true);
        {
            let mut m = sim.machine.lock().unwrap();
            m.inches = true;
            m.modal_inches = true;
        }
        let controller = checkpoint.start(&sim);
        let s = restored(&controller, target);
        assert!(!s.options.initial_mm);
        assert!(sim.machine.lock().unwrap().modal_inches);
        assert!(s.status.mpos.distance(Point::default()) < 0.004);
    }
    #[test]
    fn alarm_waits_for_explicit_unlock_before_restoration() {
        let sim = Simulator::legacy().unwrap();
        let checkpoint = CheckpointFile::new();
        let target = seed_position(&sim);
        let controller = checkpoint.start(&sim);
        restored(&controller, target);
        drop(controller);
        sim.reboot(true);
        sim.machine.lock().unwrap().alarm = Some(3);
        let baseline = sim.commands().len();
        let controller = checkpoint.start(&sim);
        wait(&controller, |s| {
            s.status.state == "Alarm" && s.version.contains("FluidNC")
        });
        assert!(!controller.snapshot().initialized);
        assert!(
            !sim.commands()[baseline..]
                .iter()
                .any(|c| c == "$X" || c.starts_with("G10"))
        );
        assert!(checkpoint.saved(&sim).unwrap().distance(target) < 1e-9);
        controller.send(Action::Unlock);
        restored(&controller, target);
    }
    #[test]
    fn rejected_or_unverified_restoration_preserves_checkpoint_and_blocks_motion() {
        for rejected in [true, false] {
            let sim = Simulator::legacy().unwrap();
            let checkpoint = CheckpointFile::new();
            let target = seed_position(&sim);
            let controller = checkpoint.start(&sim);
            restored(&controller, target);
            drop(controller);
            sim.reboot(true);
            {
                let mut m = sim.machine.lock().unwrap();
                m.reject_offsets = rejected;
                m.ignore_offsets = !rejected;
            }
            let controller = checkpoint.start(&sim);
            let s = wait(&controller, |s| s.error.is_some());
            assert!(!s.initialized && !s.can_jog() && !s.can_run());
            assert!(checkpoint.saved(&sim).unwrap().distance(target) < 1e-9);
            assert!(s.status.mpos.distance(Point::default()) < 0.001);
        }
    }
    #[test]
    fn app_restart_during_running_job_keeps_live_coordinates() {
        let sim = Simulator::legacy().unwrap();
        let checkpoint = CheckpointFile::new();
        let controller = checkpoint.start(&sim);
        wait(&controller, |s| s.initialized && s.status.position_known);
        controller.send(Action::Load {
            name: "restart.nc".into(),
            text: "G21G90\nM3S1\nG1X100F60\nM5\nM30".into(),
        });
        wait(&controller, |s| s.can_run());
        controller.send(Action::Run);
        wait(&controller, |s| s.status.state == "Run");
        drop(controller);
        let baseline = sim.commands().len();
        let controller = checkpoint.start(&sim);
        let s = wait(&controller, |s| s.initialized && s.status.state == "Run");
        assert!(!s.can_jog() && !s.can_run());
        assert!(
            !sim.commands()[baseline..]
                .iter()
                .any(|c| c.starts_with("G10") || c.starts_with("$LocalFS/Run="))
        );
    }
    #[test]
    fn changing_controller_does_not_restore_another_machines_position() {
        let sim = Simulator::legacy().unwrap();
        let other = Simulator::legacy().unwrap();
        let checkpoint = CheckpointFile::new();
        let target = seed_position(&sim);
        let controller = checkpoint.start(&sim);
        restored(&controller, target);
        controller.send(Action::Connect {
            address: other.address.clone(),
            http: other.http.clone(),
        });
        wait(&controller, |s| {
            s.connected
                && s.initialized
                && s.status.position_known
                && s.status.wpos == Point::default()
        });
        assert!(!other.commands().iter().any(|c| c.starts_with("G10")));
        assert!(checkpoint.saved(&sim).unwrap().distance(target) < 1e-9);
        controller.send(Action::Connect {
            address: sim.address.clone(),
            http: sim.http.clone(),
        });
        restored(&controller, target);
    }
    #[test]
    fn unknown_gcode_is_preserved_in_the_verified_controller_file() {
        let sim = Simulator::legacy().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| s.initialized);
        controller.send(Action::Load {
            name: "passthrough.nc".into(),
            text: "(CAM)\nN10 M65 P0\nG1X10F600\nM123Q2\nG38.2X1.234567F60\nM30".into(),
        });
        let ready = wait(&controller, |s| s.can_run());
        let expected = "N1M65P0\nN2G1X10F600\nN3M123Q2\nN4G38.2X1.234567F60\nN5M30\n";
        assert_eq!(ready.program.unwrap().uploaded, expected);
        assert_eq!(sim.machine.lock().unwrap().file, expected);
        protocol::verify(&sim.http, expected).unwrap();
    }

    #[test]
    fn full_upload_run_pause_restore_stop_and_reconnect() {
        let sim = Simulator::legacy().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| s.initialized);
        controller.send(Action::Load {
            name: "test.nc".into(),
            text: "G21G90\nM3S1\nG4P0.123456\nG1X100F600\nM5\nM30".into(),
        });
        let ready = wait(&controller, |s| s.ready);
        let program = ready.program.unwrap();
        assert_eq!(program.total.dwell, 0.123456);
        assert_eq!(program.uploaded.matches("G4").count(), 1);
        assert!(protocol::verify(&sim.http, &program.uploaded).is_ok());
        controller.send(Action::Run);
        wait(&controller, |s| s.status.state == "Run" && s.status.torch);
        controller.send(Action::Pause);
        let held = wait(&controller, |s| s.phase == "Paused · torch off");
        assert!(!held.status.torch);
        let elapsed = held.elapsed;
        thread::sleep(Duration::from_millis(250));
        assert!((controller.snapshot().elapsed - elapsed).abs() < 0.05);
        controller.send(Action::Resume);
        let resumed = wait(&controller, |s| s.status.state == "Run");
        assert!(resumed.status.torch);
        sim.disconnect();
        wait(&controller, |s| !s.connected);
        let resumed = wait(&controller, |s| s.initialized);
        assert!(resumed.timing_uncertain);
        assert_eq!(
            sim.commands()
                .iter()
                .filter(|c| c.starts_with("$LocalFS/Run="))
                .count(),
            1,
            "Run must never be replayed"
        );
        controller.send(Action::Stop);
        let stopped = wait(&controller, |s| s.initialized && !s.job && s.status.idle());
        assert!(!stopped.status.torch);
    }
    #[test]
    fn stopping_running_or_paused_job_preserves_origin_without_coordinate_restoration() {
        for paused in [false, true] {
            let sim = Simulator::legacy().unwrap();
            let checkpoint = CheckpointFile::new();
            let start = seed_position(&sim);
            let origin = sim.machine.lock().unwrap().wco;
            let controller = checkpoint.start(&sim);
            restored(&controller, start);
            controller.send(Action::Load {
                name: "stop-origin.nc".into(),
                text: "G21G90G54\nM3S1\nG1X300Y100F600\nM5\nM30".into(),
            });
            wait(&controller, |s| s.can_run());
            controller.send(Action::Run);
            wait(&controller, |s| {
                s.status.state == "Run" && s.status.wpos.distance(start) > 1.0
            });
            if paused {
                controller.send(Action::Pause);
                wait(&controller, |s| s.phase == "Paused · torch off");
            }
            let before = sim.commands().len();
            controller.send(Action::Stop);
            let stopped = wait(&controller, |s| s.initialized && !s.job && s.status.idle());
            let position = {
                let machine = sim.machine.lock().unwrap();
                assert_eq!(machine.wco, origin, "Stop must preserve the work origin");
                assert!(!machine.torch && machine.alarm.is_none());
                machine.position
            };
            assert!(stopped.status.wpos.distance(position) < 0.001);
            assert!(checkpoint.saved(&sim).unwrap().distance(position) < 0.001);
            assert!(
                !sim.commands()[before..]
                    .iter()
                    .any(|cmd| cmd.starts_with("G10")),
                "Stopping a job must not write coordinate offsets"
            );
            // A later connection uses the checkpoint from the actual stop,
            // rather than moving the origin back to an earlier motion report.
            drop(controller);
            let before = sim.commands().len();
            let controller = checkpoint.start(&sim);
            restored(&controller, position);
            assert_eq!(sim.machine.lock().unwrap().wco, origin);
            assert!(
                !sim.commands()[before..]
                    .iter()
                    .any(|cmd| cmd.starts_with("G10"))
            );
        }
    }

    #[test]
    fn jog_cancel_and_dro_do_not_move_machine_coordinates() {
        let sim = Simulator::legacy().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| s.initialized && s.status.position_known);
        controller.send(Action::Jog {
            step: 1.0,
            x: 1.0,
            y: 0.0,
            speed: 600.0,
        });
        wait(&controller, |s| {
            s.status.state == "Jog" && s.status.wpos.x > 0.001
        });
        controller.send(Action::CancelJog);
        let before = wait(&controller, |s| s.status.idle());
        assert!(before.status.wpos.x > 0.0);
        controller.send(Action::SetCoordinate {
            axis: 'X',
            value: 25.0,
        });
        let after = wait(&controller, |s| {
            (s.status.wpos.x - 25.0).abs() < 0.001 && s.status.position_known
        });
        assert!((before.status.mpos.x - after.status.mpos.x).abs() < 0.001);
        controller.send(Action::SetWorkPosition {
            x: 42.125,
            y: -7.25,
        });
        let assigned = wait(&controller, |s| {
            s.status.position_known
                && (s.status.wpos.x - 42.125).abs() < 0.001
                && (s.status.wpos.y + 7.25).abs() < 0.001
        });
        assert!(assigned.status.mpos.distance(after.status.mpos) < 0.001);
        assert_eq!(assigned.status.wpos.z, after.status.wpos.z);
        assert!(
            sim.commands()
                .iter()
                .any(|cmd| cmd == "G10L20P1X42.125000Y-7.250000")
        );
    }
    #[test]
    fn reconnect_while_paused_retains_torch_restore_intent() {
        let sim = Simulator::legacy().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| s.initialized && s.status.position_known);
        controller.send(Action::Load {
            name: "pause.nc".into(),
            text: "G21G90\nM3S1\nG1X100F600\nM5\nM30".into(),
        });
        wait(&controller, |s| s.can_run());
        controller.send(Action::Run);
        wait(&controller, |s| s.status.state == "Run" && s.status.torch);
        controller.send(Action::Pause);
        wait(&controller, |s| s.phase == "Paused · torch off");
        sim.disconnect();
        wait(&controller, |s| !s.connected);
        let s = wait(&controller, |s| {
            s.initialized && s.phase == "Paused · torch off"
        });
        assert!(!s.status.torch);
        controller.send(Action::Resume);
        let resumed = wait(&controller, |s| s.status.state == "Run");
        assert!(resumed.status.torch);
        controller.send(Action::Stop);
        wait(&controller, |s| s.initialized && !s.job && !s.status.torch);
    }
    #[test]
    fn completion_after_reconnect_does_not_wait_for_the_lost_run_ack() {
        let sim = Simulator::legacy().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| s.initialized && s.status.position_known);
        controller.send(Action::Load {
            name: "short.nc".into(),
            text: "G21G90\nM3S1\nG1X20F600\nM5\nM30".into(),
        });
        wait(&controller, |s| s.can_run());
        controller.send(Action::Run);
        wait(&controller, |s| s.status.state == "Run");
        sim.disconnect();
        wait(&controller, |s| !s.connected);
        wait(&controller, |s| s.initialized);
        let ended = wait(&controller, |s| !s.job && s.status.idle());
        assert!(ended.timing_uncertain);
        assert_eq!(
            sim.commands()
                .iter()
                .filter(|s| s.starts_with("$LocalFS/Run="))
                .count(),
            1
        );
    }
    #[test]
    fn verification_catches_same_length_corruption() {
        let sim = Simulator::legacy().unwrap();
        let data = "N1G0X1\n";
        protocol::upload(&sim.http, data, |_| {}).unwrap();
        sim.machine.lock().unwrap().file = "N1G0X9\n".into();
        assert!(protocol::verify(&sim.http, data).is_err());
    }
    #[test]
    fn arbitrary_controller_files_round_trip_binary_names_and_empty_files() {
        let sim = Simulator::legacy().unwrap();
        let scratch = CheckpointFile::new();
        let folder = scratch.0.parent().unwrap();
        std::fs::create_dir_all(folder).unwrap();
        let destination = folder.join("backup.bin");
        let data = b"\0\xff\xfe\r\nPlasmaWiFiBoundary7f6c3d\r\nunchanged bytes\0";
        for (name, data) in [
            ("settings + #%? résumé.bin", data.as_slice()),
            ("empty.txt", b"".as_slice()),
        ] {
            let info = protocol::upload_file(&sim.http, name, data, |_| {}).unwrap();
            assert_eq!(info.bytes, data.len());
            assert_eq!(
                protocol::download_file(&sim.http, name, &destination).unwrap(),
                data.len()
            );
            assert_eq!(std::fs::read(&destination).unwrap(), data);
            assert!(
                protocol::list_files(&sim.http)
                    .unwrap()
                    .iter()
                    .any(|file| file.name == name && file.bytes == data.len())
            );
        }
        let original = sim.machine.lock().unwrap().files["config.yaml"].clone();
        assert!(protocol::upload_file(&sim.http, "../config.yaml", b"bad", |_| {}).is_err());
        assert_eq!(sim.machine.lock().unwrap().files["config.yaml"], original);
        std::fs::write(&destination, b"existing backup").unwrap();
        assert!(protocol::download_file(&sim.http, "missing.yaml", &destination).is_err());
        assert_eq!(std::fs::read(&destination).unwrap(), b"existing backup");
    }

    #[test]
    fn config_transfers_preserve_the_loaded_job_and_work_in_alarm() {
        let sim = Simulator::legacy().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| s.initialized && s.status.position_known);
        controller.send(Action::Load {
            name: "job.nc".into(),
            text: "G21G90\nG1X100F60\nM30".into(),
        });
        wait(&controller, |s| s.can_run());
        let job = sim.machine.lock().unwrap().file.clone();
        let scratch = CheckpointFile::new();
        let folder = scratch.0.parent().unwrap();
        std::fs::create_dir_all(folder).unwrap();
        let config = folder.join("config.yaml");
        controller.send(Action::ListFiles);
        wait(&controller, |s| {
            !s.transferring && s.files.iter().any(|f| f.name == "config.yaml")
        });
        controller.send(Action::DownloadFile {
            name: "config.yaml".into(),
            path: config.clone(),
        });
        wait(&controller, |s| {
            s.files_message.starts_with("Downloaded config.yaml")
        });
        assert_eq!(
            std::fs::read(&config).unwrap(),
            include_bytes!("../config.yaml")
        );
        let changed = b"# Keep comments and precision\r\nname: test\r\nuse_line_numbers: true\r\n";
        std::fs::write(&config, changed).unwrap();
        controller.send(Action::UploadFile {
            path: config.clone(),
        });
        let uploaded = wait(&controller, |s| {
            s.files_message.starts_with("Uploaded config.yaml") && !s.transferring
        });
        assert!(uploaded.can_run());
        assert_eq!(sim.machine.lock().unwrap().files["config.yaml"], changed);
        assert_eq!(sim.machine.lock().unwrap().file, job);
        sim.machine.lock().unwrap().alarm = Some(3);
        wait(&controller, |s| s.status.state == "Alarm");
        controller.send(Action::DownloadFile {
            name: "config.yaml".into(),
            path: folder.join("alarm-backup.yaml"),
        });
        wait(&controller, |s| {
            !s.transferring && s.files_message.contains("alarm-backup.yaml")
        });
        assert_eq!(
            std::fs::read(folder.join("alarm-backup.yaml")).unwrap(),
            changed
        );
        assert_eq!(sim.machine.lock().unwrap().alarm, Some(3));
        assert!(
            !sim.commands()
                .iter()
                .any(|command| command == "$X" || command.starts_with("$LocalFS/Run="))
        );
    }

    #[test]
    fn replacing_plasma_through_files_invalidates_the_selected_job() {
        let sim = Simulator::legacy().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| s.initialized && s.status.position_known);
        controller.send(Action::Load {
            name: "job.nc".into(),
            text: "G21G90\nG1X100F60\nM30".into(),
        });
        wait(&controller, |s| s.can_run());
        let scratch = CheckpointFile::new();
        std::fs::create_dir_all(scratch.0.parent().unwrap()).unwrap();
        let path = scratch.0.with_file_name("plasma.nc");
        std::fs::write(&path, "G0X12\n").unwrap();
        controller.send(Action::UploadFile { path });
        let uploaded = wait(&controller, |s| {
            s.files_message.starts_with("Uploaded plasma.nc")
        });
        assert!(!uploaded.ready && !uploaded.can_run());
        assert_eq!(sim.machine.lock().unwrap().file, "G0X12\n");
    }
    #[test]
    fn completion_ack_handles_jobs_shorter_than_status_poll_interval() {
        let sim = Simulator::legacy().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| s.initialized && s.status.position_known);
        controller.send(Action::Load {
            name: "tiny.nc".into(),
            text: "G21G90\nG0X0\nM30".into(),
        });
        wait(&controller, |s| s.can_run());
        controller.send(Action::Run);
        let s = wait(&controller, |s| s.phase == "Completed");
        assert!(!s.job);
        assert_eq!(s.progress, 1.0);
    }
    #[test]
    fn jog_speed_changes_keep_moving_without_cancellation_or_changing_job_override() {
        let sim = Simulator::legacy().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| s.initialized && s.status.position_known);
        controller.send(Action::Feed(0x91));
        wait(&controller, |s| {
            (s.status.feed_override - 1.1).abs() < 0.001
        });
        let start = controller.snapshot().status.wpos;
        controller.send(Action::Jog {
            x: 1.0,
            y: 0.0,
            speed: 600.0,
            step: 20.0,
        });
        controller.send(Action::FinishJog);
        wait(&controller, |s| s.status.state == "Jog");
        let before = sim.commands().len();
        controller.send(Action::JogSpeed {
            speed: 2400.0,
            boosted: false,
        });
        wait(&controller, |_| {
            sim.commands()[before..]
                .iter()
                .any(|cmd| cmd.starts_with("$J=") && cmd.ends_with("F2400.0"))
        });
        let before = sim.commands().len();
        controller.send(Action::JogSpeed {
            speed: 600.0,
            boosted: false,
        });
        wait(&controller, |_| {
            sim.commands()[before..]
                .iter()
                .any(|cmd| cmd.starts_with("$J=") && cmd.ends_with("F600.0"))
        });
        let done = wait(&controller, |s| {
            s.status.idle() && !s.jog_restarting && (s.status.wpos.x - start.x - 20.0).abs() < 0.001
        });
        assert!((done.status.feed_override - 1.1).abs() < 0.001);
        assert!(!done.status.torch && done.alarm.is_none());
        assert!(!done.console.iter().any(|s| s.contains("cancel jog")));
        assert_eq!(sim.machine.lock().unwrap().jog_cancel_count, 0);
    }

    #[test]
    fn jog_override_shift_changes_running_packets_and_restores_user_percentage_on_completion() {
        let sim = Simulator::start().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| s.jog_override_supported == Some(true));
        for byte in [0x91, 0x91, 0x91, 0x93, 0x93, 0x93] {
            controller.send(Action::Feed(byte));
        }
        wait(&controller, |s| {
            (s.status.feed_override - 1.33).abs() < 0.001
        });
        controller.send(Action::JogInput {
            directions: [0, 0, 0],
            presses: [1, 0, 0],
            speed: 600.0,
            boosted: false,
            step: 40.0,
        });
        wait(&controller, |s| {
            s.status.state == "Jog" && s.status.feed == 600.0
        });
        controller.send(Action::JogSpeed {
            speed: 600.0,
            boosted: true,
        });
        let fast = wait(&controller, |s| s.status.feed == 2400.0);
        assert_eq!(fast.status.feed_override, 1.0);
        controller.send(Action::JogSpeed {
            speed: 600.0,
            boosted: false,
        });
        wait(&controller, |s| {
            s.status.feed == 600.0 && s.status.feed_override == 0.25
        });
        let done = wait(&controller, |s| {
            s.status.idle() && !s.jog_override_active && s.status.wpos.x > 39.99
        });
        assert!((done.status.feed_override - 1.33).abs() < 0.001);
        assert!(!done.console.iter().any(|line| line.contains("cancel jog")));
        let machine = sim.machine.lock().unwrap();
        assert_eq!(machine.jog_cancel_count, 0);
        assert!(
            machine
                .commands
                .iter()
                .filter(|cmd| cmd.starts_with("$J=") && cmd.as_str() != crate::jog_override::PROBE)
                .all(|cmd| cmd.ends_with("F2400.0P1"))
        );
    }

    #[test]
    fn jog_override_restores_after_cancel_stop_disconnect_and_close() {
        for operation in ["cancel", "stop", "disconnect", "close"] {
            let sim = Simulator::start().unwrap();
            let checkpoint = CheckpointFile::new();
            let controller = checkpoint.start(&sim);
            wait(&controller, |s| s.jog_override_supported == Some(true));
            controller.send(Action::Feed(0x91));
            controller.send(Action::Feed(0x93));
            wait(&controller, |s| {
                (s.status.feed_override - 1.11).abs() < 0.001
            });
            controller.send(Action::JogInput {
                directions: [0, 0, 0],
                presses: [1, 0, 0],
                speed: 600.0,
                boosted: false,
                step: 100.0,
            });
            wait(&controller, |s| {
                s.status.state == "Jog" && s.status.feed_override == 0.25
            });
            let path = checkpoint.0.with_file_name("jog-override.json");
            assert_eq!(
                crate::jog_override::JogRecovery::load(path.clone())
                    .unwrap()
                    .get(&sim.address),
                Some(111)
            );
            match operation {
                "close" => {
                    drop(controller);
                    let m = sim.machine.lock().unwrap();
                    assert!((m.feed - 1.11).abs() < 0.001);
                    assert!(m.jogs.is_empty());
                    assert_eq!(
                        crate::jog_override::JogRecovery::load(path)
                            .unwrap()
                            .get(&sim.address),
                        None
                    );
                    continue;
                }
                "cancel" => controller.send(Action::CancelJog),
                "stop" => controller.send(Action::Stop),
                "disconnect" => {
                    sim.disconnect();
                    wait(&controller, |s| !s.connected);
                }
                _ => unreachable!(),
            }
            let before_reconnect = sim.commands().len();
            let done = wait(&controller, |s| {
                s.initialized && s.status.idle() && !s.jog_override_active
            });
            assert!(
                (done.status.feed_override - 1.11).abs() < 0.001,
                "{operation}"
            );
            assert_eq!(
                crate::jog_override::JogRecovery::load(path)
                    .unwrap()
                    .get(&sim.address),
                None
            );
            if operation == "disconnect" {
                assert!(
                    !sim.commands()[before_reconnect..]
                        .iter()
                        .any(|cmd| cmd.starts_with("$J=") && cmd != crate::jog_override::PROBE)
                );
            }
        }
    }

    #[test]
    fn jog_override_busy_probe_retries_without_motion_or_changing_override() {
        let sim = Simulator::start().unwrap();
        sim.machine.lock().unwrap().jog_probe_error = Some(8);
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |_| {
            sim.commands()
                .iter()
                .any(|cmd| cmd == crate::jog_override::PROBE)
        });
        assert_eq!(controller.snapshot().jog_override_supported, None);
        sim.machine.lock().unwrap().jog_probe_error = None;
        let ready = wait(&controller, |s| s.jog_override_supported == Some(true));
        assert!(ready.error.is_none());
        let m = sim.machine.lock().unwrap();
        assert!(m.jogs.is_empty() && m.position == Point::default());
        assert_eq!(m.feed, 1.0);
    }

    #[test]
    fn jog_override_app_restart_cancels_abandoned_jog_and_recovers_user_percentage() {
        let sim = Simulator::start().unwrap();
        let checkpoint = CheckpointFile::new();
        let recovery_path = checkpoint.0.with_file_name("jog-override.json");
        let mut recovery = crate::jog_override::JogRecovery::load(recovery_path.clone()).unwrap();
        recovery.begin(&sim.address, 133).unwrap();
        sim.machine.lock().unwrap().feed = 0.25;
        let mut link = crate::protocol::Link::connect(&sim.address).unwrap();
        link.command("$J=G21G91X100F2400P1").unwrap();
        let deadline = Instant::now() + Duration::from_secs(2);
        while sim.machine.lock().unwrap().jogs.is_empty() {
            assert!(Instant::now() < deadline);
            thread::sleep(Duration::from_millis(5));
        }
        let controller = checkpoint.start(&sim);
        let ready = wait(&controller, |s| {
            s.initialized && s.status.idle() && !s.jog_override_active
        });
        assert!((ready.status.feed_override - 1.33).abs() < 0.001);
        assert_eq!(
            crate::jog_override::JogRecovery::load(recovery_path)
                .unwrap()
                .get(&sim.address),
            None
        );
        let m = sim.machine.lock().unwrap();
        assert!(m.jogs.is_empty());
        assert_eq!(
            m.commands
                .iter()
                .filter(|cmd| cmd.as_str() == "$J=G21G91X100F2400P1")
                .count(),
            1
        );
        assert!(!m.commands.iter().any(|cmd| cmd.starts_with("G10")));
    }

    #[test]
    fn hull_trace_is_closed_xy_only_torch_off_and_returns_to_start() {
        let sim = Simulator::legacy().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| s.initialized && s.status.position_known);
        controller.send(Action::SetCoordinate {
            axis: 'X',
            value: 3.0,
        });
        wait(&controller, |s| {
            (s.status.wpos.x - 3.0).abs() < 0.001 && s.status.position_known
        });
        controller.send(Action::SetCoordinate {
            axis: 'Y',
            value: 4.0,
        });
        wait(&controller, |s| {
            (s.status.wpos.y - 4.0).abs() < 0.001 && s.status.position_known
        });
        controller.send(Action::Load {
            name: "hull.nc".into(),
            text: "G21G90\nG0X10Y0\nM3S1\nG1X10Y10F600\nX5Y5\nX0Y10\nM5\nM30".into(),
        });
        wait(&controller, |s| s.can_run());
        let start = controller.snapshot().status.wpos;
        controller.send(Action::TraceHull {
            speed: 777.0,
            boosted: false,
        });
        let tracing = wait(&controller, |s| s.tracing);
        assert!(!tracing.can_run() && !tracing.can_jog());
        let done = wait(&controller, |s| s.phase.starts_with("Hull trace complete"));
        assert!(!done.status.torch);
        assert!(done.status.wpos.distance(start) < 0.001);
        let commands = sim.commands();
        let moves: Vec<_> = commands
            .iter()
            .filter(|c| c.starts_with("G21G90G94G1"))
            .collect();
        assert!(moves.len() >= 5);
        for command in &moves {
            assert!(command.ends_with("F3108.0"));
            assert!(!command.contains('Z') && !command.contains("M3"));
        }
        assert!(moves.iter().any(|c| c.contains("X10.00000Y10.00000")));
        assert!(
            !commands
                .iter()
                .any(|c| c.starts_with("$J=") && c.as_str() != crate::jog_override::PROBE)
        );
        assert!(!commands.iter().any(|c| c.starts_with("$LocalFS/Run=")));
        controller.send(Action::TraceHull {
            speed: 600.0,
            boosted: false,
        });
        wait(&controller, |s| s.tracing && s.status.state == "Run");
        controller.send(Action::CancelTrace);
        wait(&controller, |s| !s.tracing && s.status.idle());
        let count = sim
            .commands()
            .iter()
            .filter(|c| c.starts_with("G21G90G94G1"))
            .count();
        thread::sleep(Duration::from_millis(350));
        assert_eq!(
            count,
            sim.commands()
                .iter()
                .filter(|c| c.starts_with("G21G90G94G1"))
                .count(),
            "Trace must not resume after cancellation"
        );
    }
    #[test]
    fn trace_shift_updates_queued_g1_motion_and_restores_exact_user_override_on_cancel() {
        let sim = Simulator::legacy().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| s.initialized && s.status.position_known);
        for byte in [0x91, 0x91, 0x91, 0x93, 0x93, 0x93] {
            controller.send(Action::Feed(byte));
        }
        wait(&controller, |s| {
            (s.status.feed_override - 1.33).abs() < 0.001
        });
        controller.send(Action::Load {
            name: "trace.nc".into(),
            text: "G21G90\nG1X100Y0F600\nY100\nX0\nY0".into(),
        });
        wait(&controller, |s| s.can_run());
        controller.send(Action::TraceHull {
            speed: 600.0,
            boosted: false,
        });
        wait(&controller, |s| {
            s.tracing && s.status.state == "Run" && s.status.feed == 600.0
        });
        controller.send(Action::TraceSpeed { boosted: true });
        let fast = wait(&controller, |s| s.status.feed == 2400.0);
        assert_eq!(fast.status.feed_override, 1.0);
        controller.send(Action::TraceSpeed { boosted: false });
        let slow = wait(&controller, |s| s.status.feed == 600.0);
        assert_eq!(slow.status.feed_override, 0.25);
        assert!(!slow.console.iter().any(|s| s.contains("cancel jog")
            || s.contains("soft reset")
            || s.contains("feed hold")));
        assert!(
            !sim.commands()
                .iter()
                .any(|c| c.starts_with("$J=") && c.as_str() != crate::jog_override::PROBE)
        );
        controller.send(Action::CancelTrace);
        let restored = wait(&controller, |s| {
            !s.tracing && s.initialized && s.status.idle()
        });
        assert!((restored.status.feed_override - 1.33).abs() < 0.001);
        assert!(restored.alarm.is_none());
        let machine = sim.machine.lock().unwrap();
        assert!(machine.stream.is_empty());
        assert!(!machine.torch);
    }

    #[test]
    fn trace_completion_restores_modal_units_distance_and_feed_override() {
        let sim = Simulator::legacy().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| s.initialized && s.status.position_known);
        controller.send(Action::Console("G20G91G1F12".into()));
        wait(&controller, |s| {
            !s.options.initial_mm && !s.options.initial_absolute
        });
        controller.send(Action::Feed(0x92));
        wait(&controller, |s| {
            (s.status.feed_override - 0.9).abs() < 0.001
        });
        controller.send(Action::Load {
            name: "tiny.nc".into(),
            text: "G21G90\nG1X1Y0F600\nY1\nX0\nY0".into(),
        });
        wait(&controller, |s| s.can_run());
        controller.send(Action::TraceHull {
            speed: 600.0,
            boosted: true,
        });
        let done = wait(&controller, |s| {
            s.phase.starts_with("Hull trace complete") && !s.tracing
        });
        assert!((done.status.feed_override - 0.9).abs() < 0.001);
        assert!(!done.options.initial_mm && !done.options.initial_absolute);
        assert!((done.options.initial_feed - 304.8).abs() < 0.001);
        assert!(done.status.wpos.distance(Point::default()) < 0.001);
    }

    #[test]
    fn trace_completion_after_arc_mode_does_not_enter_a_reset_loop() {
        for motion in [2, 3] {
            let sim = Simulator::legacy().unwrap();
            // Model the parser state left by a previous arc, without moving.
            sim.machine
                .lock()
                .unwrap()
                .update_modals(&format!("G21G90G94G{motion}F600"));
            let scratch = CheckpointFile::new();
            let controller = scratch.start(&sim);
            wait(&controller, |s| s.initialized && s.status.position_known);
            controller.send(Action::Load {
                name: "tiny.nc".into(),
                text: "G21G90\nG1X1Y0F600\nY1\nX0\nY0".into(),
            });
            wait(&controller, |s| s.can_run());
            controller.send(Action::TraceHull {
                speed: 600.0,
                boosted: true,
            });
            let done = wait(&controller, |s| {
                s.phase.starts_with("Hull trace complete") && !s.tracing
            });
            assert!(done.error.is_none(), "{:?}", done.error);
            assert_eq!(done.options.initial_motion, 0);
            assert!(done.status.wpos.distance(Point::default()) < 0.001);
            assert!(!done.console.iter().any(|line| line.contains("soft reset")));
            assert!(
                crate::trace::TraceRecovery::load(scratch.0.with_file_name("trace-restore.json"))
                    .unwrap()
                    .get(&sim.address)
                    .is_none()
            );
        }
    }

    #[test]
    fn app_restart_recovers_legacy_arc_restore_without_deleting_state() {
        for modal in ["G21G90G94G2F600", "G20G91G94G3F12", "G21G90G94G1F0"] {
            let sim = Simulator::legacy().unwrap();
            let scratch = CheckpointFile::new();
            let recovery_path = scratch.0.with_file_name("trace-restore.json");
            let mut recovery = crate::trace::TraceRecovery::load(recovery_path.clone()).unwrap();
            recovery
                .begin(
                    &sim.address,
                    crate::trace::SavedTrace {
                        feed: 143,
                        modal: modal.into(),
                    },
                )
                .unwrap();
            let start = seed_position(&sim);
            sim.machine.lock().unwrap().feed = 0.25;
            let controller = scratch.start(&sim);
            let done = wait(&controller, |s| {
                s.initialized && s.status.idle() && !s.tracing
            });
            assert!(done.error.is_none(), "{:?}", done.error);
            assert!((done.status.feed_override - 1.43).abs() < 0.001);
            assert_eq!(done.options.initial_motion, 0);
            assert!(done.status.wpos.distance(start) < 0.001);
            assert!(
                crate::trace::TraceRecovery::load(recovery_path)
                    .unwrap()
                    .get(&sim.address)
                    .is_none()
            );
            assert!(
                !sim.commands()
                    .iter()
                    .any(|cmd| cmd != crate::jog_override::PROBE
                        && (cmd.contains('X') || cmd.contains('Y')))
            );
        }
    }

    #[test]
    fn closing_during_a_trace_stops_motion_and_restores_override() {
        let sim = Simulator::legacy().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| s.initialized && s.status.position_known);
        controller.send(Action::Feed(0x91));
        wait(&controller, |s| {
            (s.status.feed_override - 1.1).abs() < 0.001
        });
        controller.send(Action::Load {
            name: "long.nc".into(),
            text: "G21G90\nG1X100Y0F600\nY100\nX0\nY0".into(),
        });
        wait(&controller, |s| s.can_run());
        controller.send(Action::TraceHull {
            speed: 600.0,
            boosted: false,
        });
        wait(&controller, |s| s.tracing && s.status.state == "Run");
        drop(controller);
        let machine = sim.machine.lock().unwrap();
        assert_eq!(machine.state(), "Idle");
        assert!((machine.feed - 1.1).abs() < 0.001);
        assert!(machine.alarm.is_none() && machine.stream.is_empty());
    }

    #[test]
    fn app_restart_recovers_a_borrowed_override_and_never_replays_the_trace() {
        let sim = Simulator::legacy().unwrap();
        let scratch = CheckpointFile::new();
        let recovery_path = scratch.0.with_file_name("trace-restore.json");
        let mut recovery = crate::trace::TraceRecovery::load(recovery_path.clone()).unwrap();
        recovery
            .begin(
                &sim.address,
                crate::trace::SavedTrace {
                    feed: 143,
                    modal: "G21G90G94G0F60".into(),
                },
            )
            .unwrap();
        {
            let mut machine = sim.machine.lock().unwrap();
            machine.feed = 0.25;
            machine.command("G21G90G94G1X100Y0F2400");
        }
        let before = sim.commands().len();
        let controller = scratch.start(&sim);
        let done = wait(&controller, |s| {
            s.initialized && s.status.idle() && !s.tracing
        });
        assert!((done.status.feed_override - 1.43).abs() < 0.001);
        assert!(
            !sim.commands()[before..]
                .iter()
                .any(|c| c.starts_with("G21G90G94G1"))
        );
        assert!(
            crate::trace::TraceRecovery::load(recovery_path)
                .unwrap()
                .get(&sim.address)
                .is_none()
        );
        assert!(sim.machine.lock().unwrap().stream.is_empty());
    }

    #[test]
    fn trace_rejection_and_alarm_restore_the_override_without_claiming_completion() {
        for alarm in [false, true] {
            let sim = Simulator::legacy().unwrap();
            let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
            wait(&controller, |s| s.initialized && s.status.position_known);
            controller.send(Action::Feed(0x91));
            wait(&controller, |s| {
                (s.status.feed_override - 1.1).abs() < 0.001
            });
            controller.send(Action::Load {
                name: "long.nc".into(),
                text: "G21G90\nG1X100Y0F600\nY100\nX0\nY0".into(),
            });
            wait(&controller, |s| s.can_run());
            if !alarm {
                sim.machine.lock().unwrap().reject_stream = true;
            }
            controller.send(Action::TraceHull {
                speed: 600.0,
                boosted: false,
            });
            if alarm {
                wait(&controller, |s| s.tracing && s.status.state == "Run");
                let mut machine = sim.machine.lock().unwrap();
                machine.alarm = Some(1);
                machine.stream.clear();
            }
            let done = wait(&controller, |s| {
                !s.tracing
                    && (s.status.feed_override - 1.1).abs() < 0.001
                    && (s.error.is_some() || s.phase.contains("alarm"))
            });
            assert!(!done.phase.starts_with("Hull trace complete"));
            assert!(sim.machine.lock().unwrap().stream.is_empty());
        }
    }

    #[test]
    fn console_is_separate_and_updates_dro_and_override_promptly() {
        let sim = Simulator::legacy().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| s.initialized && s.status.position_known);
        let started = Instant::now();
        controller.send(Action::Console("G10L20P1X42".into()));
        let changed = wait(&controller, |s| (s.status.wpos.x - 42.0).abs() < 0.001);
        assert!(started.elapsed() < Duration::from_millis(500));
        assert!(changed.console.iter().any(|l| l == "> G10L20P1X42"));
        assert!(changed.console.iter().any(|l| l == "ok"));
        assert!(
            !changed
                .log
                .iter()
                .any(|l| l.contains("G10L20P1X42") || l == "ok")
        );
        // Repeating the same offset edit does not trigger FluidNC's changed-WCO
        // auto report. We must still obtain fresh offsets without a long wait.
        let before = sim.commands().len();
        let started = Instant::now();
        controller.send(Action::Console("G10L20P1X42".into()));
        wait(&controller, |s| {
            s.status.position_known
                && s.status.wco_known
                && sim.commands()[before..]
                    .iter()
                    .any(|cmd| cmd == "$Report/Interval=100")
        });
        assert!(started.elapsed() < Duration::from_millis(500));
        let started = Instant::now();
        controller.send(Action::Feed(0x91));
        wait(&controller, |s| {
            (s.status.feed_override - 1.1).abs() < 0.001
        });
        assert!(started.elapsed() < Duration::from_millis(500));
    }
    #[test]
    fn console_replies_and_errors_leave_job_completion_on_its_own_channel() {
        let sim = Simulator::legacy().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| s.initialized);
        controller.send(Action::Load {
            name: "console-job.nc".into(),
            text: "G21G90\nG1X20F600\nM30".into(),
        });
        wait(&controller, |s| s.can_run());
        controller.send(Action::Run);
        wait(&controller, |s| s.status.state == "Run");
        controller.send(Action::Console("$G".into()));
        controller.send(Action::Console("G21G90G94G1X999F600".into()));
        let running = wait(&controller, |s| {
            s.error
                .as_ref()
                .is_some_and(|error| error.contains("error:8"))
        });
        assert!(running.job);
        assert_eq!(running.status.state, "Run");
        let done = wait(&controller, |s| s.phase == "Completed");
        assert!(!done.job && done.status.wpos.x >= 19.0);
        assert!(!done.console.iter().any(|line| line.contains("soft reset")));
        assert_eq!(
            sim.commands()
                .iter()
                .filter(|cmd| cmd.starts_with("$LocalFS/Run="))
                .count(),
            1
        );
    }
    #[test]
    fn normal_stop_avoids_abort_alarm_and_unlock_clears_alarm_message() {
        let sim = Simulator::legacy().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| s.initialized && s.status.position_known);
        controller.send(Action::Load {
            name: "stop.nc".into(),
            text: "G21G90\nM3S1\nG1X100F600\nM5\nM30".into(),
        });
        wait(&controller, |s| s.can_run());
        controller.send(Action::Run);
        wait(&controller, |s| s.status.state == "Run" && s.status.torch);
        controller.send(Action::Console("$G".into()));
        wait(&controller, |s| {
            s.console.iter().any(|line| line == "> $G")
                && s.console.iter().rev().take(3).any(|line| line == "ok")
        });
        assert!(
            controller.snapshot().job,
            "The console acknowledgement must not end the running job"
        );
        controller.send(Action::Stop);
        wait(&controller, |s| s.initialized && !s.job && s.status.idle());
        assert!(sim.machine.lock().unwrap().alarm.is_none());
        assert!(!controller.snapshot().console.iter().any(|l| l == "ALARM:3"));
        // The simulator also models the old immediate-reset failure case.
        wait(&controller, |s| s.can_run());
        controller.send(Action::Run);
        wait(&controller, |s| s.status.state == "Run");
        controller.send(Action::Stop);
        controller.send(Action::Stop); // repeated Stop is an immediate reset fallback
        let alarm = wait(&controller, |s| {
            s.alarm.as_deref() == Some("ALARM:3") && !s.status.torch
        });
        assert!(!alarm.status.torch);
        wait(&controller, |s| s.status.state == "Alarm");
        controller.send(Action::Unlock);
        let unlocked = wait(&controller, |s| s.status.idle());
        assert!(unlocked.alarm.is_none());
    }
    #[test]
    fn hull_trace_rejects_lit_torch_and_never_restarts_after_reconnect() {
        let sim = Simulator::legacy().unwrap();
        let controller = Controller::start(sim.address.clone(), sim.http.clone(), None);
        wait(&controller, |s| s.initialized && s.status.position_known);
        controller.send(Action::Load {
            name: "trace.nc".into(),
            text: "G21G90\nG0X10\nG1Y10F600\nX0\nY0\nM30".into(),
        });
        wait(&controller, |s| s.can_run());
        sim.machine.lock().unwrap().torch = true;
        wait(&controller, |s| s.status.torch);
        controller.send(Action::TraceHull {
            speed: 600.0,
            boosted: false,
        });
        let rejected = wait(&controller, |s| {
            s.error.as_ref().is_some_and(|e| e.contains("torch off"))
        });
        assert!(!rejected.tracing);
        assert!(!sim.commands().iter().any(|c| c.starts_with("G21G90G94G1")));
        sim.machine.lock().unwrap().torch = false;
        wait(&controller, |s| !s.status.torch);
        controller.send(Action::TraceHull {
            speed: 600.0,
            boosted: false,
        });
        wait(&controller, |s| s.tracing && s.status.state == "Run");
        sim.disconnect();
        let disconnected = wait(&controller, |s| !s.connected);
        assert!(!disconnected.tracing);
        let count = sim
            .commands()
            .iter()
            .filter(|c| c.starts_with("G21G90G94G1"))
            .count();
        let reconnected = wait(&controller, |s| {
            s.initialized && s.status.idle() && !s.tracing
        });
        assert!(!reconnected.tracing);
        assert_eq!(
            count,
            sim.commands()
                .iter()
                .filter(|c| c.starts_with("G21G90G94G1"))
                .count()
        );
    }
}
