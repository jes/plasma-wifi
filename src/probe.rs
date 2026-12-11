use crate::gcode::{self, Point, Program};
use anyhow::{Context, Result, ensure};
use serde::{Deserialize, Serialize};
use std::fmt::Write as _;

pub const FILE: &str = "plasma-probed.nc";
const MAX_SAMPLES: usize = 10_000;
pub const POSITION_EPSILON: f64 = 0.04;

#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize)]
#[serde(default)]
pub struct Settings {
    pub trip_offset: Option<f64>,
    pub travel_z: Option<f64>,
    pub lower_z: Option<f64>,
    pub feed: Option<f64>,
    pub travel_feed: Option<f64>,
    pub max_change: Option<f64>,
}

#[derive(Clone, Copy)]
pub struct Limits {
    pub trip_offset: f64,
    pub travel_z: f64,
    pub lower_z: f64,
    pub feed: f64,
    pub travel_feed: f64,
    pub max_change: f64,
}

impl Settings {
    pub fn limits(self) -> Result<Limits> {
        let value = |value: Option<f64>, name| {
            value
                .filter(|v| v.is_finite())
                .with_context(|| format!("Set {name} in Settings → Contour probing"))
        };
        let limits = Limits {
            trip_offset: value(self.trip_offset, "probe trip offset")?,
            travel_z: value(self.travel_z, "probe travel Z")?,
            lower_z: value(self.lower_z, "probe lower Z limit")?,
            feed: value(self.feed, "probe feed")?,
            travel_feed: value(self.travel_feed, "probe XY travel feed")?,
            max_change: value(self.max_change, "maximum adjacent height change")?,
        };
        ensure!(
            (limits.travel_z - limits.lower_z).is_finite()
                && limits.travel_z - limits.lower_z > POSITION_EPSILON,
            "Probe travel Z must be above the lower Z limit"
        );
        ensure!(
            limits.trip_offset >= 0.0 && limits.trip_offset < limits.travel_z - limits.lower_z,
            "Probe trip offset is outside the configured Z range"
        );
        ensure!(
            limits.feed > 0.0 && limits.travel_feed > 0.0 && limits.max_change > 0.0,
            "Probe feeds and maximum adjacent height change must be positive"
        );
        Ok(limits)
    }
}

pub fn requested(program: &Program) -> bool {
    program.source_lines.iter().any(|line| {
        let line = line.to_ascii_uppercase();
        line.contains("PW_PROBE_CONTOUR") || line.contains("PW_END_CONTOUR")
    })
}

#[derive(Clone, Copy)]
pub struct Sample {
    pub point: Point,
    pub distance: f64,
}

struct Contour {
    start: usize,
    end: usize,
    samples: std::ops::Range<usize>,
}

pub struct Plan {
    contours: Vec<Contour>,
    pub samples: Vec<Sample>,
}

struct OpenContour {
    start: usize,
    pierce: Point,
    step: f64,
    ignition: bool,
    has_pierce_z: bool,
    path: Vec<Motion>,
}

fn xy(a: Point, b: Point) -> f64 {
    (a.x - b.x).hypot(a.y - b.y)
}

#[derive(Clone, Copy)]
struct Motion {
    start: Point,
    end: Point,
    arc: Option<gcode::ArcGeometry>,
}

impl Motion {
    fn from_block(block: &gcode::Block) -> Self {
        Self {
            start: block.path[0],
            end: block.position,
            arc: block.arc,
        }
    }

    fn length(self) -> f64 {
        self.arc.map_or_else(
            || xy(self.start, self.end),
            |arc| arc.radius * arc.sweep.abs(),
        )
    }

    fn point(self, fraction: f64) -> Point {
        let mut p = self.start.lerp(self.end, fraction);
        if let Some(arc) = self.arc
            && (0.0..1.0).contains(&fraction)
            && fraction > 0.0
        {
            let angle = (self.start.y - arc.center.y).atan2(self.start.x - arc.center.x)
                + fraction * arc.sweep;
            p.x = arc.center.x + arc.radius * angle.cos();
            p.y = arc.center.y + arc.radius * angle.sin();
        }
        p
    }
}

fn auxiliary_m(word: &gcode::Word) -> bool {
    word.letter == 'M' && !matches!(word.value, 0.0 | 2.0 | 3.0 | 5.0 | 30.0)
}

fn auxiliary_word(word: &gcode::Word) -> bool {
    auxiliary_m(word)
        || !matches!(
            word.letter,
            'G' | 'M' | 'X' | 'Y' | 'Z' | 'I' | 'J' | 'K' | 'R' | 'F'
        )
}

impl Plan {
    pub fn new(program: &Program) -> Result<Self> {
        let mut result = Self {
            contours: Vec::new(),
            samples: Vec::new(),
        };
        let mut blocks = program.blocks.iter().peekable();
        let mut active: Option<OpenContour> = None;
        let mut last_xy = None;
        let mut recently_closed = false;
        let mut end_before_m5 = false;
        let mut ended = false;
        let mut torch = false;
        let mut has_z_since_travel = false;
        let mut pierce_z_source = None;
        let mut after_ignition = false;
        let mut units = None;
        let mut absolute = false;
        let mut g54 = false;
        let mut feed_mode = false;
        let mut xy_plane = false;
        for (source, line) in program.source_lines.iter().enumerate() {
            let number = source + 1;
            let text = line.trim().to_ascii_uppercase();
            if text.contains("PW_PROBE_CONTOUR") {
                let step = text
                    .strip_prefix("(PW_PROBE_CONTOUR STEP_MM=")
                    .and_then(|s| s.strip_suffix(')'))
                    .filter(|s| !s.is_empty() && s.bytes().all(|c| c.is_ascii_digit() || c == b'.'))
                    .and_then(|s| s.parse::<f64>().ok())
                    .filter(|s| s.is_finite() && *s > 0.0)
                    .with_context(|| {
                        format!(
                            "Line {number}: expected (PW_PROBE_CONTOUR STEP_MM=<positive distance>)"
                        )
                    })?;
                ensure!(
                    !ended && active.is_none() && (!torch || after_ignition),
                    "Line {number}: place the probe request after M3 and its pierce dwell, before the first cut move"
                );
                let pierce = last_xy.with_context(|| {
                    format!("Line {number}: add an explicit G0 with X and Y at the pierce point")
                })?;
                let start = if torch {
                    pierce_z_source.with_context(|| {
                        format!("Line {number}: put the pierce Z move on its own line before M3")
                    })?
                } else {
                    source
                };
                active = Some(OpenContour {
                    start,
                    pierce,
                    step,
                    ignition: torch,
                    has_pierce_z: torch,
                    path: Vec::new(),
                });
                recently_closed = false;
                continue;
            }
            if text.contains("PW_END_CONTOUR") {
                ensure!(
                    text == "(PW_END_CONTOUR)",
                    "Line {number}: put (PW_END_CONTOUR) on its own line"
                );
                if recently_closed {
                    recently_closed = false;
                } else {
                    ensure!(
                        !end_before_m5 && active.as_ref().is_some_and(|contour| contour.ignition),
                        "Line {number}: PW_END_CONTOUR must be next to the closing M5"
                    );
                    end_before_m5 = true;
                }
                continue;
            }
            let Some(block) = blocks.next_if(|block| block.source == source) else {
                continue;
            };
            recently_closed = false;
            if ended {
                continue;
            }
            let words = gcode::words(&block.code)?
                .with_context(|| format!("Line {number}: unsupported syntax in a probe job"))?;
            let has = |letter, value| words.iter().any(|w| w.letter == letter && w.value == value);
            ensure!(
                !end_before_m5 || has('M', 5.0),
                "Line {number}: M5 must be the next command after PW_END_CONTOUR"
            );
            let axis = |letter| words.iter().any(|w| w.letter == letter);
            let auxiliary = words.iter().any(auxiliary_m);
            let only_ignition_accessories = block.path.is_empty()
                && words.iter().all(|w| {
                    auxiliary && auxiliary_word(w)
                        || has('G', 4.0) && (w.letter == 'P' || w.letter == 'G' && w.value == 4.0)
                });
            after_ignition = has('M', 3.0) || after_ignition && only_ignition_accessories;
            for w in &words {
                match (w.letter, w.value) {
                    ('G', 20.0 | 21.0) => units = Some(w.value),
                    ('G', 90.0) => absolute = true,
                    ('G', 54.0) => g54 = true,
                    ('G', 94.0) => feed_mode = true,
                    ('G', 17.0) => xy_plane = true,
                    ('G', 0.0 | 1.0 | 2.0 | 3.0 | 4.0 | 40.0 | 49.0 | 80.0 | 91.1)
                    | ('M', _)
                    | ('X' | 'Y' | 'Z' | 'I' | 'J' | 'K' | 'R' | 'F' | 'P' | 'S', _) => {}
                    _ if auxiliary && auxiliary_word(w) => {}
                    _ => anyhow::bail!(
                        "Line {number}: {}{} is unsupported in a probe job",
                        w.letter,
                        w.value
                    ),
                }
            }
            ensure!(
                !(auxiliary && block.arc.is_some() && axis('P')),
                "Line {number}: put auxiliary M codes on a separate line from arcs with P"
            );
            if !block.path.is_empty() {
                ensure!(
                    units.is_some() && absolute && g54 && feed_mode && xy_plane,
                    "Line {number}: declare G20 or G21 and G90 G54 G94 G17 before motion"
                );
            }
            if has('M', 3.0) || has('M', 5.0) {
                ensure!(
                    words.iter().all(|w| w.letter == 'M' || w.letter == 'S'),
                    "Line {number}: put torch commands on separate lines"
                );
            }
            if has('M', 3.0) {
                ensure!(
                    !torch && has_z_since_travel,
                    "Line {number}: move to an explicit pierce Z before ignition"
                );
                torch = true;
            }
            if has('M', 2.0) || has('M', 30.0) {
                ensure!(
                    active.is_none() && !torch,
                    "Line {number}: close the contour and turn the torch off before ending"
                );
                ended = true;
            }
            let motion = (!block.path.is_empty()).then(|| Motion::from_block(block));
            let travels_xy = motion.is_some_and(|m| m.length() > 1e-8);
            let xy_rapid = block.rapid && (axis('X') || axis('Y'));
            if xy_rapid {
                ensure!(
                    !torch && !axis('Z'),
                    "Line {number}: use separate torch-off XY and Z rapids"
                );
                has_z_since_travel = false;
                pierce_z_source = None;
                last_xy = (axis('X') && axis('Y')).then_some(block.position);
            } else if travels_xy {
                last_xy = None;
                has_z_since_travel = false;
                pierce_z_source = None;
            } else if axis('Z') && !block.path.is_empty() {
                has_z_since_travel = true;
                if !torch {
                    pierce_z_source = words
                        .iter()
                        .all(|w| {
                            matches!(w.letter, 'Z' | 'F')
                                || w.letter == 'G' && matches!(w.value, 0.0 | 1.0)
                        })
                        .then_some(source);
                }
            }
            if let Some(open) = &mut active {
                if has('M', 5.0) {
                    ensure!(
                        open.ignition,
                        "Line {number}: probe request has no ignition"
                    );
                    let contour = active.take().unwrap();
                    result.close(contour, source)?;
                    recently_closed = !end_before_m5;
                    end_before_m5 = false;
                    last_xy = None;
                } else if has('M', 3.0) {
                    ensure!(
                        open.has_pierce_z,
                        "Line {number}: specify pierce Z after the probe comment"
                    );
                    open.ignition = true;
                } else if !block.path.is_empty() {
                    ensure!(
                        words.iter().all(|w| matches!(
                            w.letter,
                            'X' | 'Y' | 'Z' | 'I' | 'J' | 'K' | 'R' | 'F' | 'P'
                        ) || auxiliary && auxiliary_word(w)
                            || w.letter == 'G' && matches!(w.value, 0.0 | 1.0 | 2.0 | 3.0)),
                        "Line {number}: separate motion from modal and accessory commands in a marked contour"
                    );
                    ensure!(
                        !xy_rapid && (!travels_xy || open.ignition && !block.rapid),
                        "Line {number}: marked contours only allow cutting XY moves after ignition"
                    );
                    if !open.ignition && axis('Z') {
                        open.has_pierce_z = true;
                    }
                    if travels_xy {
                        open.path.push(motion.unwrap());
                    }
                }
            }
            if has('M', 5.0) {
                torch = false;
                pierce_z_source = None;
            }
        }
        ensure!(
            active.is_none(),
            "A probe request is missing its closing M5"
        );
        ensure!(
            !result.contours.is_empty(),
            "No valid contour probe requests"
        );
        Ok(result)
    }

    fn close(&mut self, contour: OpenContour, end: usize) -> Result<()> {
        let first = self.samples.len();
        self.samples.push(Sample {
            point: contour.pierce,
            distance: 0.0,
        });
        let mut distance = 0.0;
        let mut next = contour.step;
        for movement in &contour.path {
            let length = movement.length();
            while next < distance + length - 1e-8 {
                ensure!(
                    self.samples.len() < MAX_SAMPLES,
                    "Too many probe samples; increase STEP_MM"
                );
                self.samples.push(Sample {
                    point: movement.point(((next - distance) / length).clamp(0.0, 1.0)),
                    distance: next,
                });
                next += contour.step;
            }
            distance += length;
        }
        ensure!(
            distance > 1e-8,
            "Line {}: marked contour has no XY cut",
            contour.start + 1
        );
        ensure!(
            self.samples.len() < MAX_SAMPLES,
            "Too many probe samples; increase STEP_MM"
        );
        self.samples.push(Sample {
            point: contour.path.last().unwrap().end,
            distance,
        });
        self.contours.push(Contour {
            start: contour.start,
            end,
            samples: first..self.samples.len(),
        });
        Ok(())
    }

    pub fn check_sample(
        &self,
        heights: &[f64],
        height: f64,
        limits: Limits,
        wco: Point,
    ) -> Result<()> {
        let index = heights.len();
        ensure!(
            height.is_finite() && height + wco.z < limits.travel_z - POSITION_EPSILON,
            "Probe sample {} leaves no clearance below travel Z",
            index + 1
        );
        if self.samples[index].distance > 0.0 {
            ensure!(
                (height - heights[index - 1]).abs() <= limits.max_change,
                "Probe sample {} differs too much from the preceding sample",
                index + 1
            );
        }
        Ok(())
    }

    pub fn compensate(
        &self,
        program: &Program,
        heights: &[f64],
        limits: Limits,
        wco: Point,
    ) -> Result<String> {
        ensure!(
            self.samples.len() == heights.len(),
            "Incomplete contour map"
        );
        let mut out = String::new();
        let mut blocks = program.blocks.iter().peekable();
        let mut contours = self.contours.iter().peekable();
        let mut current: Option<(&Contour, usize)> = None;
        let mut distance = 0.0;
        let mut unit = 1.0;
        let check_z = |work: f64, line| -> Result<f64> {
            let machine = work + wco.z;
            ensure!(
                machine >= limits.lower_z - 1e-8 && machine <= limits.travel_z + 1e-8,
                "Line {line}: resulting Z {machine:.3} is outside the configured probing Z range"
            );
            Ok(work)
        };
        for (source, line) in program.source_lines.iter().enumerate() {
            if contours.peek().is_some_and(|c| c.start == source) {
                let contour = contours.next().unwrap();
                current = Some((contour, contour.samples.start));
                distance = 0.0;
            }
            let comment = line.trim().to_ascii_uppercase();
            if comment.starts_with("(PW_PROBE_CONTOUR ") || comment == "(PW_END_CONTOUR)" {
                continue;
            }
            if current.is_some_and(|(c, _)| c.end == source) {
                current = None;
            }
            let Some(block) = blocks.next_if(|block| block.source == source) else {
                writeln!(out, "{line}")?;
                continue;
            };
            let words = gcode::words(&block.code)?;
            if let Some(words) = &words {
                for w in words {
                    match (w.letter, w.value) {
                        ('G', 20.0) => unit = 25.4,
                        ('G', 21.0) => unit = 1.0,
                        _ => {}
                    }
                }
            }
            if let Some((contour, index)) = &mut current
                && !block.path.is_empty()
            {
                let motion = Motion::from_block(block);
                let length = motion.length();
                let end = distance + length;
                let mut breaks = vec![1.0];
                while *index + 1 < contour.samples.end
                    && self.samples[*index + 1].distance <= end + 1e-8
                {
                    *index += 1;
                    if length > 1e-8 {
                        let fraction = (self.samples[*index].distance - distance) / length;
                        if fraction > 1e-8 && fraction < 1.0 - 1e-8 {
                            breaks.push(fraction);
                        }
                    }
                }
                if let Some(arc) = motion.arc {
                    // Keep each generated arc at half a turn or less so an
                    // intermediate endpoint cannot be confused with a full circle.
                    let parts = (arc.sweep.abs() / std::f64::consts::PI).ceil() as usize;
                    breaks.extend((1..parts).map(|part| part as f64 / parts as f64));
                }
                breaks.sort_by(f64::total_cmp);
                let samples = &self.samples[contour.samples.clone()];
                let rounded = |value: f64| (value / unit * 1000.0).round() / 1000.0;
                let mut accessory_words = String::new();
                if let Some(words) = &words
                    && words.iter().any(auxiliary_m)
                {
                    for word in words.iter().filter(|word| auxiliary_word(word)) {
                        write!(accessory_words, " {}", word.original_text)?;
                    }
                }
                let mut from = motion.start;
                for fraction in breaks {
                    let p = motion.point(fraction);
                    let at = distance + length * fraction;
                    let right = samples.partition_point(|sample| sample.distance <= at);
                    let sample_index = contour.samples.start + right.saturating_sub(1);
                    let height = if right == 0 || right >= samples.len() {
                        heights[sample_index]
                    } else {
                        let a = self.samples[sample_index].distance;
                        let b = self.samples[sample_index + 1].distance;
                        heights[sample_index]
                            + (heights[sample_index + 1] - heights[sample_index]) * (at - a)
                                / (b - a)
                    };
                    let z = check_z(p.z + height, source + 1)? / unit;
                    if block.rapid {
                        writeln!(out, "G0 Z{z:.6}{accessory_words}")?;
                    } else if let Some(arc) = motion.arc {
                        if fraction < 1.0
                            && rounded(from.x) == rounded(p.x)
                            && rounded(from.y) == rounded(p.y)
                        {
                            continue;
                        }
                        // Use the XY coordinates the controller will actually receive
                        // when calculating relative arc centers.
                        let i = rounded(arc.center.x) - rounded(from.x);
                        let j = rounded(arc.center.y) - rounded(from.y);
                        ensure!(
                            rounded(from.x) != rounded(p.x) || rounded(from.y) != rounded(p.y),
                            "Line {}: arc segment is too short for the uploaded coordinate precision",
                            source + 1
                        );
                        writeln!(
                            out,
                            "G{} X{:.3} Y{:.3} Z{z:.6} I{i:.3} J{j:.3} F{:.6}{accessory_words}",
                            block.motion,
                            rounded(p.x),
                            rounded(p.y),
                            block.feed_mm / unit
                        )?;
                    } else {
                        writeln!(
                            out,
                            "G1 X{:.6} Y{:.6} Z{z:.6} F{:.6}{accessory_words}",
                            p.x / unit,
                            p.y / unit,
                            block.feed_mm / unit
                        )?;
                    }
                    accessory_words.clear();
                    from = p;
                }
                distance = end;
                continue;
            }
            if !block.path.is_empty()
                && let Some(words) = &words
            {
                if block.rapid && words.iter().any(|w| matches!(w.letter, 'X' | 'Y')) {
                    let units = if unit == 1.0 { "G21" } else { "G20" };
                    writeln!(
                        out,
                        "{units} G90 G54 G0 Z{:.6}",
                        (limits.travel_z - wco.z) / unit
                    )?;
                }
                if words.iter().any(|w| w.letter == 'Z') {
                    check_z(block.position.z, source + 1)?;
                }
                if !words
                    .iter()
                    .any(|w| w.letter == 'G' && matches!(w.value, 0.0 | 1.0 | 2.0 | 3.0))
                {
                    writeln!(out, "G{} {line}", block.motion)?;
                    continue;
                }
            }
            writeln!(out, "{line}")?;
        }
        Ok(out)
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Stage {
    Origin,
    Arm,
    Raise,
    Travel,
    Touch,
    Upload,
    Start,
}

pub struct Wait {
    pub sent: std::time::Instant,
    pub timeout: std::time::Duration,
    pub ack: Option<std::time::Instant>,
    pub target: Point,
    pub trigger: Option<Point>,
    pub origin: Option<Point>,
}

pub struct Cycle {
    pub plan: Plan,
    pub limits: Limits,
    pub wco: Point,
    pub heights: Vec<f64>,
    pub stage: Stage,
    pub wait: Option<Wait>,
}
