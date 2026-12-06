//! Hand guidance, lossless capture, and offline joint-space replay planning.
//!
//! Fitting and FK previews belong on the caller's worker. Sampling and approach
//! rebasing have no I/O, allocation, filtering, or dependency on feedback cadence.

use crate::kinematics::{Kinematics, Pose};
use crate::trajectory::MotionTuning;
use serde::{Deserialize, Serialize};
use std::sync::Arc;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Point {
    pub t_ms: u64,
    pub q: [f64; 7],
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Summary {
    pub id: String,
    pub name: String,
    pub created_at_ms: i64,
    pub side: String,
    pub tcp: Pose,
    pub duration_ms: u64,
    pub sample_count: usize,
    pub outcome: String,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Trajectory {
    #[serde(flatten)]
    pub summary: Summary,
    pub points: Vec<Point>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Status {
    pub id: String,
    pub request_id: String,
    pub state: String,
    pub recording: bool,
    pub sample_count: usize,
    pub duration_ms: u64,
    pub progress: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub elapsed_ms: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub approach_duration_ms: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub approach_origin: Option<[f64; 7]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wire: Option<PlaybackWire>,
    pub trajectory_id: Option<String>,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct PlaybackWire {
    pub elapsed_ms: f64,
    pub q: [f64; 7],
}

const CHUNK_SIZE: usize = 256;

#[derive(Debug)]
struct Chunk {
    previous: Option<Arc<Chunk>>,
    points: Vec<Point>,
}

// A long capture must not recursively drop an unbounded linked chunk chain.
impl Drop for Chunk {
    fn drop(&mut self) {
        let mut previous = self.previous.take();
        while let Some(chunk) = previous {
            match Arc::try_unwrap(chunk) {
                Ok(mut chunk) => previous = chunk.previous.take(),
                Err(_) => break,
            }
        }
    }
}

#[derive(Clone, Debug)]
pub struct Capture {
    pub summary: Summary,
    tail: Option<Arc<Chunk>>,
}

impl Capture {
    /// The journal retains one owner after commit until all control snapshots
    /// have released their copies. Only its worker retires the final chunks.
    pub(crate) fn can_retire(&self) -> bool {
        self.tail
            .as_ref()
            .is_none_or(|tail| Arc::strong_count(tail) == 1)
    }

    pub(crate) fn shares_data(&self, other: &Self) -> bool {
        match (&self.tail, &other.tail) {
            (Some(a), Some(b)) => Arc::ptr_eq(a, b),
            (None, None) => true,
            _ => false,
        }
    }

    #[cfg(test)]
    pub(crate) fn data_alive(&self) -> impl Fn() -> bool + Send + use<> {
        let weak = self.tail.as_ref().map(Arc::downgrade);
        move || weak.as_ref().is_some_and(|weak| weak.strong_count() > 0)
    }

    /// Flatten only on a worker; cloning Capture itself shares every raw point.
    pub fn trajectory(&self) -> Trajectory {
        let mut chunks = Vec::new();
        let mut tail = self.tail.as_deref();
        while let Some(chunk) = tail {
            chunks.push(chunk);
            tail = chunk.previous.as_deref();
        }
        let mut points = Vec::with_capacity(self.summary.sample_count);
        for chunk in chunks.into_iter().rev() {
            points.extend_from_slice(&chunk.points);
        }
        Trajectory {
            summary: self.summary.clone(),
            points,
        }
    }
}

#[derive(Debug)]
pub struct Recorder {
    summary: Summary,
    tail: Option<Arc<Chunk>>,
    current: Vec<Point>,
}

impl Recorder {
    pub fn new(mut summary: Summary) -> Self {
        summary.sample_count = 0;
        summary.duration_ms = 0;
        Self {
            summary,
            tail: None,
            current: Vec::with_capacity(CHUNK_SIZE),
        }
    }

    /// Retain every feedback sample, including identical positions/timestamps.
    /// Chunk rollover never reallocates or copies the existing capture.
    pub fn push(&mut self, mut point: Point) {
        point.t_ms = point.t_ms.max(self.summary.duration_ms);
        self.summary.duration_ms = point.t_ms;
        self.summary.sample_count += 1;
        if self.current.len() == CHUNK_SIZE {
            let points = std::mem::replace(&mut self.current, Vec::with_capacity(CHUNK_SIZE));
            self.tail = Some(Arc::new(Chunk {
                previous: self.tail.take(),
                points,
            }));
        }
        self.current.push(point);
    }

    pub fn sample_count(&self) -> usize {
        self.summary.sample_count
    }

    pub fn duration_ms(&self) -> u64 {
        self.summary.duration_ms
    }

    pub fn finish(mut self, outcome: &str) -> Capture {
        self.summary.outcome = outcome.to_owned();
        if !self.current.is_empty() {
            self.tail = Some(Arc::new(Chunk {
                previous: self.tail.take(),
                points: self.current,
            }));
        }
        Capture {
            summary: self.summary,
            tail: self.tail,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct GuidanceSample {
    pub q: [f64; 7],
    pub stiffness: f64,
    pub settled: bool,
    pub dragging: bool,
}

#[derive(Clone, Debug)]
pub struct Guidance {
    transition_s: f64,
    dragging: bool,
    started_at: Option<f64>,
    from_q: [f64; 7],
    hold_q: [f64; 7],
    from_stiffness: f64,
}

impl Guidance {
    /// The caller validates its editable, positive transition duration.
    pub fn new(q: [f64; 7], transition_s: f64) -> Self {
        Self {
            transition_s,
            dragging: false,
            started_at: None,
            from_q: q,
            hold_q: q,
            from_stiffness: 1.0,
        }
    }

    pub fn set_drag(&mut self, pressed: bool, measured: [f64; 7], t: f64) {
        if pressed == self.dragging {
            return;
        }
        let current = self.sample(t, measured);
        self.from_q = current.q;
        self.from_stiffness = current.stiffness;
        self.hold_q = measured;
        self.dragging = pressed;
        self.started_at = Some(t);
    }

    pub fn sample(&self, t: f64, measured: [f64; 7]) -> GuidanceSample {
        let Some(started_at) = self.started_at else {
            return GuidanceSample {
                q: self.hold_q,
                stiffness: 1.0,
                settled: true,
                dragging: false,
            };
        };
        let u = if self.transition_s > 0.0 {
            ((t - started_at) / self.transition_s).clamp(0.0, 1.0)
        } else {
            1.0
        };
        let target = if self.dragging { measured } else { self.hold_q };
        let stiffness = if self.dragging { 0.0 } else { 1.0 };
        let blend = ease(u);
        GuidanceSample {
            q: std::array::from_fn(|i| lerp(self.from_q[i], target[i], blend)),
            stiffness: lerp(self.from_stiffness, stiffness, blend),
            settled: u >= 1.0,
            dragging: self.dragging,
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct PlaybackOptions {
    pub speed_scale: f64,
    pub smoothing_s: f64,
}

impl Default for PlaybackOptions {
    fn default() -> Self {
        Self {
            speed_scale: 1.0,
            smoothing_s: 0.12,
        }
    }
}

impl PlaybackOptions {
    pub fn validate(&self) -> Result<(), String> {
        if !self.speed_scale.is_finite() || self.speed_scale <= 0.0 {
            return Err("teaching speed_scale must be finite and positive".into());
        }
        if !self.smoothing_s.is_finite() || self.smoothing_s < 0.0 {
            return Err("teaching smoothing_s must be finite and nonnegative".into());
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Sample {
    pub q: [f64; 7],
    pub dq: [f64; 7],
    pub ddq: [f64; 7],
}

impl Sample {
    fn hold(q: [f64; 7]) -> Self {
        Self {
            q,
            dq: [0.0; 7],
            ddq: [0.0; 7],
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Limits {
    velocity: [f64; 7],
    acceleration: f64,
    jerk: f64,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Approach {
    origin: [f64; 7],
    target: [f64; 7],
    pub(crate) duration: f64,
}

impl Approach {
    pub(crate) fn for_motion(
        origin: [f64; 7],
        target: [f64; 7],
        velocity: [f64; 7],
        tuning: MotionTuning,
    ) -> Result<Self, String> {
        Self::new(
            origin,
            target,
            Limits {
                velocity,
                acceleration: tuning.acceleration,
                jerk: tuning.jerk,
            },
        )
    }

    fn new(origin: [f64; 7], target: [f64; 7], limits: Limits) -> Result<Self, String> {
        let mut duration: f64 = 0.0;
        for i in 0..7 {
            let distance = (target[i] - origin[i]).abs();
            if !origin[i].is_finite() || !distance.is_finite() {
                return Err("teaching approach anchor is non-finite or unrepresentable".into());
            }
            // Exact extrema of 10u^3 - 15u^4 + 6u^5 and its derivatives.
            duration = duration
                .max(1.875 * (distance / limits.velocity[i]))
                .max((10.0 / 3.0_f64.sqrt()).sqrt() * (distance / limits.acceleration).sqrt())
                .max(60.0_f64.cbrt() * (distance / limits.jerk).cbrt());
        }
        duration *= 1.0 + 256.0 * f64::EPSILON;
        if !duration.is_finite() {
            return Err("teaching approach duration is unrepresentable".into());
        }
        Ok(Self {
            origin,
            target,
            duration,
        })
    }

    pub(crate) fn sample(&self, t: f64) -> Sample {
        if t <= 0.0 {
            return Sample::hold(self.origin);
        }
        if t >= self.duration {
            return Sample::hold(self.target);
        }
        let u = t / self.duration;
        let position = ease(u);
        let velocity = 30.0 * u * u * (1.0 - u) * (1.0 - u);
        let acceleration = 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u);
        Sample {
            q: std::array::from_fn(|i| lerp(self.origin[i], self.target[i], position)),
            dq: std::array::from_fn(|i| {
                (self.target[i] - self.origin[i]) / self.duration * velocity
            }),
            ddq: std::array::from_fn(|i| {
                (self.target[i] - self.origin[i]) / self.duration / self.duration * acceleration
            }),
        }
    }
}

#[derive(Debug)]
struct Segment {
    start: f64,
    end: f64,
    hold: bool,
    // Power coefficients in local normalized time, with the actual q in c0.
    coefficients: [[f64; 6]; 7],
}

impl Segment {
    fn sample(&self, u: f64, rate: f64, acceleration: f64) -> Sample {
        let mut sample = Sample::hold([0.0; 7]);
        for i in 0..7 {
            let c = self.coefficients[i];
            let (first, second, _) = derivatives(c);
            sample.q[i] = polynomial(&c, u);
            let tangent = polynomial(&first, u);
            sample.dq[i] = tangent * rate;
            sample.ddq[i] = polynomial(&second, u) * rate * rate + tangent * acceleration;
        }
        sample
    }
}

fn derivatives(c: [f64; 6]) -> ([f64; 5], [f64; 4], [f64; 3]) {
    (
        [c[1], 2.0 * c[2], 3.0 * c[3], 4.0 * c[4], 5.0 * c[5]],
        [2.0 * c[2], 6.0 * c[3], 12.0 * c[4], 20.0 * c[5]],
        [6.0 * c[3], 24.0 * c[4], 60.0 * c[5]],
    )
}

#[derive(Debug)]
struct Path {
    segments: Vec<Segment>,
    terminal: [f64; 7],
    duration: f64,
}

impl Path {
    fn first(&self) -> [f64; 7] {
        self.segments
            .first()
            .map_or(self.terminal, |segment| segment.coefficients.map(|c| c[0]))
    }

    #[cfg(test)]
    fn sample(&self, t: f64, speed: f64) -> Sample {
        if t <= 0.0 {
            return Sample::hold(self.first());
        }
        if t >= self.duration || self.segments.is_empty() {
            return Sample::hold(self.terminal);
        }
        let index = self.segments.partition_point(|segment| segment.end <= t);
        let segment = &self.segments[index];
        let h = segment.end - segment.start;
        segment.sample((t - segment.start) / h, speed / h, 0.0)
    }
}

/// A normalized quintic maps elapsed fraction x to the fitted span's
/// progress u. Endpoint slopes are in units of u/x, with zero acceleration.
#[derive(Clone, Copy, Debug)]
struct ClockSpan {
    start: f64,
    end: f64,
    start_speed: f64,
    end_speed: f64,
}

impl ClockSpan {
    fn coefficients(self) -> [f64; 6] {
        let from = self.start_speed;
        let to = self.end_speed;
        [
            0.0,
            from,
            0.0,
            10.0 - 6.0 * from - 4.0 * to,
            -15.0 + 8.0 * from + 7.0 * to,
            6.0 - 3.0 * from - 3.0 * to,
        ]
    }

    fn progress(self, x: f64) -> (f64, f64, f64, f64) {
        // Mirror around the midpoint so both endpoints evaluate without
        // subtracting nearly equal terms in the derivatives.
        if x > 0.5 {
            let reversed = Self {
                start_speed: self.end_speed,
                end_speed: self.start_speed,
                ..self
            };
            let (u, v, a, j) = reversed.progress(1.0 - x);
            return (1.0 - u, v, -a, j);
        }
        let [_, from, _, c3, c4, c5] = self.coefficients();
        let u = x * (from + x * x * (c3 + x * (c4 + x * c5)));
        let v = from + x * x * (3.0 * c3 + x * (4.0 * c4 + x * 5.0 * c5));
        let a = x * (6.0 * c3 + x * (12.0 * c4 + x * 20.0 * c5));
        let jerk = 6.0 * c3 + x * (24.0 * c4 + x * 60.0 * c5);
        (u, v, a, jerk)
    }

    fn elapsed_at(self, u: f64) -> f64 {
        if u <= 0.0 {
            return self.start;
        }
        if u >= 1.0 {
            return self.end;
        }
        if self.start_speed == 1.0 && self.end_speed == 1.0 {
            return lerp(self.start, self.end, u);
        }
        let (mut low, mut high) = (0.0, 1.0);
        for _ in 0..48 {
            let mid = (low + high) * 0.5;
            if self.progress(mid).0 < u {
                low = mid;
            } else {
                high = mid;
            }
        }
        lerp(self.start, self.end, (low + high) * 0.5)
    }
}

#[derive(Debug)]
struct PlaybackClock {
    spans: Vec<ClockSpan>,
    duration: f64,
    retiming: Retiming,
    limiting_interval: Option<LimitingInterval>,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Retiming {
    Requested,
    Local,
    Global,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Derivative {
    Velocity,
    Acceleration,
    Jerk,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct LimitingInterval {
    pub axis: usize,
    pub kind: Derivative,
    pub recorded_start_ms: f64,
    pub recorded_end_ms: f64,
}

/// Cloning shares the entire fitted spline. Core may rebase its small approach
/// after Arc::make_mut without copying any recorded points or coefficients.
#[derive(Clone, Debug)]
pub struct Program {
    trajectory_id: String,
    side: String,
    tcp: Pose,
    approach: Approach,
    path: Arc<Path>,
    clock: Arc<PlaybackClock>,
    limits: Limits,
    requested_speed_scale: f64,
    effective_speed_scale: f64,
    path_duration: f64,
}

impl Program {
    pub fn duration(&self) -> f64 {
        self.approach.duration + self.path_duration
    }

    pub fn approach_duration(&self) -> f64 {
        self.approach.duration
    }

    pub fn approach_origin(&self) -> [f64; 7] {
        self.approach.origin
    }

    pub fn effective_speed_scale(&self) -> f64 {
        self.effective_speed_scale
    }

    pub fn side(&self) -> &str {
        &self.side
    }

    pub fn trajectory_id(&self) -> &str {
        &self.trajectory_id
    }

    /// O(7), independent of capture size. On error the old program is unchanged.
    pub fn rebase_approach(&mut self, origin: [f64; 7]) -> Result<(), String> {
        let approach = Approach::new(origin, self.path.first(), self.limits)?;
        if !((approach.duration + self.path_duration) * 1000.0).is_finite() {
            return Err("teaching duration is unrepresentable".into());
        }
        self.approach = approach;
        Ok(())
    }

    /// Absolute elapsed program time; O(log N), with no allocation or feedback
    /// integration. The caller must publish this sampled position itself.
    pub fn sample(&self, t: f64) -> Sample {
        let t = if t.is_nan() { 0.0 } else { t };
        if t <= 0.0 {
            return Sample::hold(self.approach.origin);
        }
        if t < self.approach.duration {
            return self.approach.sample(t);
        }
        if t >= self.duration() {
            return Sample::hold(self.path.terminal);
        }
        let elapsed = t - self.approach.duration;
        let index = self.clock.spans.partition_point(|span| span.end <= elapsed);
        let Some(span) = self.clock.spans.get(index) else {
            return Sample::hold(self.path.terminal);
        };
        let segment = &self.path.segments[index];
        if segment.hold {
            return Sample::hold(segment.coefficients.map(|c| c[0]));
        }
        let duration = span.end - span.start;
        let x = ((elapsed - span.start) / duration).clamp(0.0, 1.0);
        let (u, v, a, _) = span.progress(x);
        segment.sample(u, v / duration, a / duration / duration)
    }

    /// Display samples follow the actual program, including its approach and
    /// every fitted interval. Display density does not change replay fidelity.
    pub fn preview(&self, model: &Kinematics) -> Result<Preview, String> {
        let mut points = Vec::new();
        let mut add = |t: f64, phase: &str| -> Result<(), String> {
            let joints = self.sample(t).q;
            let tcp = model.fk(&joints, &self.tcp)?.translation;
            points.push(PreviewPoint {
                t_ms: t * 1000.0,
                joints,
                tcp,
                phase: phase.to_owned(),
            });
            Ok(())
        };
        add(0.0, "approach")?;
        if self.approach.duration > 0.0 {
            for i in 1..=32 {
                add(self.approach.duration * (i as f64 / 32.0), "approach")?;
            }
        }
        add(self.approach.duration, "path")?;
        for span in &self.clock.spans {
            for i in 1..=4 {
                add(
                    self.approach.duration + span.elapsed_at(i as f64 / 4.0),
                    "path",
                )?;
            }
        }
        Ok(Preview {
            trajectory_id: self.trajectory_id.clone(),
            side: self.side.clone(),
            tcp: self.tcp,
            origin: self.approach.origin,
            duration_ms: self.duration() * 1000.0,
            approach_duration_ms: self.approach.duration * 1000.0,
            requested_speed_scale: self.requested_speed_scale,
            effective_speed_scale: self.effective_speed_scale(),
            recorded_duration_ms: Some(self.path.duration * 1000.0),
            recorded_time_map: Some(
                self.path
                    .segments
                    .iter()
                    .zip(&self.clock.spans)
                    .map(|(segment, span)| RecordedTimeSpan {
                        recorded_end_ms: segment.end * 1000.0,
                        playback_end_ms: span.end * 1000.0,
                        start_speed: span.start_speed,
                        end_speed: span.end_speed,
                    })
                    .collect(),
            ),
            retiming: Some(self.clock.retiming),
            limiting_interval: self.clock.limiting_interval,
            points,
        })
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Preview {
    pub trajectory_id: String,
    pub side: String,
    pub tcp: Pose,
    pub origin: [f64; 7],
    pub duration_ms: f64,
    pub approach_duration_ms: f64,
    pub requested_speed_scale: f64,
    pub effective_speed_scale: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub recorded_duration_ms: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub recorded_time_map: Option<Vec<RecordedTimeSpan>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub retiming: Option<Retiming>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limiting_interval: Option<LimitingInterval>,
    pub points: Vec<PreviewPoint>,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct RecordedTimeSpan {
    pub recorded_end_ms: f64,
    pub playback_end_ms: f64,
    pub start_speed: f64,
    pub end_speed: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PreviewPoint {
    pub t_ms: f64,
    pub joints: [f64; 7],
    pub tcp: [f64; 3],
    pub phase: String,
}

/// Offline only. Fit and retime between captured holds, sharing the resulting
/// geometry and playback clock between preview and execution.
pub fn plan(
    trajectory: &Trajectory,
    origin: [f64; 7],
    model: &Kinematics,
    tuning: MotionTuning,
    options: PlaybackOptions,
) -> Result<Program, String> {
    options.validate()?;
    tuning.validate()?;
    model.fk(&origin, &trajectory.summary.tcp)?;
    if !matches!(trajectory.summary.side.as_str(), "right" | "left") {
        return Err("teaching side must be right or left".into());
    }
    let limits = Limits {
        velocity: tuning.speed_limits(model.speed_limits()),
        acceleration: tuning.acceleration,
        jerk: tuning.jerk,
    };
    let mut points: Vec<Point> = Vec::with_capacity(trajectory.points.len());
    for point in &trajectory.points {
        if point.q.iter().any(|q| !q.is_finite()) {
            return Err("teaching joint position is non-finite".into());
        }
        if let Some(last) = points.last_mut() {
            if point.t_ms < last.t_ms {
                return Err("teaching timestamps must be monotonic".into());
            }
            if point.t_ms == last.t_ms {
                *last = point.clone();
                continue;
            }
        }
        points.push(point.clone());
    }
    if points.is_empty() {
        return Err("teaching trajectory is empty".into());
    }
    let first_ms = points[0].t_ms;
    let times: Vec<f64> = points
        .iter()
        .map(|point| (point.t_ms - first_ms) as f64 / 1000.0)
        .collect();
    if times.windows(2).any(|pair| pair[1] <= pair[0]) {
        return Err("teaching time intervals are unrepresentable".into());
    }
    let path = fit_recording(&times, &points, options.smoothing_s)?;
    let clock = retime(&path, limits, options.speed_scale)?;
    let path_duration = clock.duration;
    let effective_speed_scale = if clock.retiming == Retiming::Requested || path_duration == 0.0 {
        options.speed_scale
    } else {
        (path.duration / path_duration).min(options.speed_scale)
    };
    let approach = Approach::new(origin, path.first(), limits)?;
    if !((path_duration + approach.duration) * 1000.0).is_finite() {
        return Err("teaching duration is unrepresentable".into());
    }
    Ok(Program {
        trajectory_id: trajectory.summary.id.clone(),
        side: trajectory.summary.side.clone(),
        tcp: trajectory.summary.tcp,
        approach,
        path: Arc::new(path),
        clock: Arc::new(clock),
        limits,
        requested_speed_scale: options.speed_scale,
        effective_speed_scale,
        path_duration,
    })
}

fn lerp(from: f64, to: f64, blend: f64) -> f64 {
    if blend <= 0.0 {
        from
    } else if blend >= 1.0 {
        to
    } else {
        from * (1.0 - blend) + to * blend
    }
}

fn ease(u: f64) -> f64 {
    crate::trajectory::quintic_progress(u)
}

fn polynomial(c: &[f64], u: f64) -> f64 {
    c.iter().rev().fold(0.0, |value, c| value * u + c)
}

/// Symmetric exponential smoothing of the deviation from the endpoint chord.
/// Actual timestamp gaps set the filter weights; linear endpoint correction
/// retains both taught endpoint poses. No feedback sample is filtered online.
fn smooth(times: &[f64], q: &mut [[f64; 7]], smoothing_s: f64) -> Result<(), String> {
    if smoothing_s == 0.0 || q.len() <= 2 {
        return Ok(());
    }
    let duration = *times.last().unwrap();
    let first = q[0];
    let last = q[q.len() - 1];
    let residual: Vec<[f64; 7]> = q
        .iter()
        .zip(times)
        .map(|(q, t)| std::array::from_fn(|j| q[j] - lerp(first[j], last[j], t / duration)))
        .collect();
    let mut forward = vec![[0.0; 7]; q.len()];
    for i in 1..q.len() {
        let blend = -(-(times[i] - times[i - 1]) / smoothing_s).exp_m1();
        forward[i] = std::array::from_fn(|j| lerp(forward[i - 1][j], residual[i][j], blend));
    }
    let mut backward = [0.0; 7];
    let mut filtered = vec![[0.0; 7]; q.len()];
    for i in (0..q.len()).rev() {
        if i + 1 < q.len() {
            let blend = -(-(times[i + 1] - times[i]) / smoothing_s).exp_m1();
            backward = std::array::from_fn(|j| lerp(backward[j], residual[i][j], blend));
        }
        filtered[i] = std::array::from_fn(|j| 0.5 * forward[i][j] + 0.5 * backward[j]);
    }
    let left = filtered[0];
    let right = filtered[q.len() - 1];
    for i in 1..q.len() - 1 {
        let u = times[i] / duration;
        q[i] = std::array::from_fn(|j| {
            lerp(first[j], last[j], u) + filtered[i][j] - lerp(left[j], right[j], u)
        });
        if q[i].iter().any(|value| !value.is_finite()) {
            return Err("teaching smoothed position is unrepresentable".into());
        }
    }
    Ok(())
}

// The raw capture stays at its original resolution. Fit the filtered playback
// on the full span of the forward/backward smoothing so encoder intervals cannot dominate
// the derivatives. A uniform grid avoids a tiny last interval at the endpoint.
fn playback_knots(
    times: Vec<f64>,
    positions: Vec<[f64; 7]>,
    smoothing_s: f64,
) -> (Vec<f64>, Vec<[f64; 7]>) {
    if smoothing_s == 0.0 || times.len() <= 2 {
        return (times, positions);
    }
    let duration = *times.last().unwrap();
    let intervals = ((0.5 * duration / smoothing_s).floor() as usize).clamp(1, times.len() - 1);
    let mut knots = Vec::with_capacity(intervals + 1);
    let mut values = Vec::with_capacity(intervals + 1);
    knots.push(0.0);
    values.push(positions[0]);
    let mut right = 1;
    for index in 1..intervals {
        let t = duration * (index as f64 / intervals as f64);
        while times[right] < t {
            right += 1;
        }
        let u = (t - times[right - 1]) / (times[right] - times[right - 1]);
        knots.push(t);
        values.push(std::array::from_fn(|axis| {
            lerp(positions[right - 1][axis], positions[right][axis], u)
        }));
    }
    knots.push(duration);
    values.push(*positions.last().unwrap());
    (knots, values)
}

fn fit_recording(times: &[f64], points: &[Point], smoothing: f64) -> Result<Path, String> {
    const MIN_HOLD_MS: u64 = 100;
    let duration = *times.last().unwrap();
    let mut segments = Vec::new();
    let mut motion_start = 0;
    let mut start = 0;
    while start + 1 < points.len() {
        let mut end = start;
        while end + 1 < points.len() && points[start].q == points[end + 1].q {
            end += 1;
        }
        // Encoder counts can repeat for a few samples during motion. Use
        // elapsed recording time to recognize holds even with irregular
        // sampling, and retain a fully stationary capture at any duration.
        if points[end].t_ms - points[start].t_ms >= MIN_HOLD_MS
            || (start == 0 && end + 1 == points.len())
        {
            segments.extend(fit_motion(
                &times[motion_start..=start],
                &points[motion_start..=start],
                smoothing,
            )?);
            segments.push(Segment {
                start: times[start],
                end: times[end],
                hold: true,
                coefficients: points[start].q.map(|q| [q, 0.0, 0.0, 0.0, 0.0, 0.0]),
            });
            motion_start = end;
        }
        start = end + 1;
    }
    segments.extend(fit_motion(
        &times[motion_start..],
        &points[motion_start..],
        smoothing,
    )?);
    Ok(Path {
        segments,
        terminal: points.last().unwrap().q,
        duration,
    })
}

fn fit_motion(times: &[f64], points: &[Point], smoothing: f64) -> Result<Vec<Segment>, String> {
    if points.len() < 2 {
        return Ok(Vec::new());
    }
    let offset = times[0];
    let relative: Vec<_> = times.iter().map(|t| t - offset).collect();
    let mut q: Vec<_> = points.iter().map(|point| point.q).collect();
    smooth(&relative, &mut q, smoothing)?;
    let (mut knots, q) = playback_knots(relative, q, smoothing);
    for knot in &mut knots {
        *knot += offset;
    }
    // Preserve the exact boundary shared with each adjacent hold.
    *knots.last_mut().unwrap() = *times.last().unwrap();
    if knots.windows(2).any(|w| w[1] <= w[0]) {
        return Err("teaching fit intervals are unrepresentable".into());
    }
    fit(&knots, &q)
}

fn fit(times: &[f64], q: &[[f64; 7]]) -> Result<Vec<Segment>, String> {
    let mut velocity = vec![[0.0; 7]; q.len()];
    let mut acceleration = vec![[0.0; 7]; q.len()];
    for i in 1..q.len() - 1 {
        let left = times[i] - times[i - 1];
        let right = times[i + 1] - times[i];
        for j in 0..7 {
            let before = (q[i][j] - q[i - 1][j]) / left;
            let after = (q[i + 1][j] - q[i][j]) / right;
            // Derivatives of the local quadratic through the irregular knots.
            velocity[i][j] = lerp(before, after, left / (left + right));
            acceleration[i][j] = 2.0 * ((after - before) / (left + right));
        }
    }
    let mut segments = Vec::with_capacity(q.len() - 1);
    for i in 0..q.len() - 1 {
        let h = times[i + 1] - times[i];
        let coefficients = std::array::from_fn(|j| {
            let d = q[i + 1][j] - q[i][j];
            let v0 = velocity[i][j] * h;
            let v1 = velocity[i + 1][j] * h;
            let a0 = acceleration[i][j] * h * h;
            let a1 = acceleration[i + 1][j] * h * h;
            [
                q[i][j],
                v0,
                0.5 * a0,
                10.0 * d - 6.0 * v0 - 4.0 * v1 - 1.5 * a0 + 0.5 * a1,
                -15.0 * d + 8.0 * v0 + 7.0 * v1 + 1.5 * a0 - a1,
                6.0 * d - 3.0 * v0 - 3.0 * v1 - 0.5 * a0 + 0.5 * a1,
            ]
        });
        if coefficients
            .iter()
            .any(|c: &[f64; 6]| !c.iter().map(|value| value.abs()).sum::<f64>().is_finite())
        {
            return Err("teaching spline coefficients are unrepresentable".into());
        }
        segments.push(Segment {
            start: times[i],
            end: times[i + 1],
            hold: false,
            coefficients,
        });
    }
    Ok(segments)
}

type SpanBounds = [[f64; 3]; 7];

fn retime(path: &Path, limits: Limits, requested: f64) -> Result<PlaybackClock, String> {
    let mut global_speed = requested;
    let mut limiting_interval = None;
    let mut bounds = Vec::with_capacity(path.segments.len());
    let mut caps = Vec::with_capacity(path.segments.len());
    for segment in &path.segments {
        let h = segment.end - segment.start;
        let mut span_bounds = [[0.0; 3]; 7];
        let mut cap = requested;
        for (axis, (peaks, c)) in span_bounds.iter_mut().zip(segment.coefficients).enumerate() {
            let (first, second, third) = derivatives(c);
            *peaks = [
                peak_bound(&first)?,
                peak_bound(&second)?,
                peak_bound(&third)?,
            ];
            let [v, a, j] = [peaks[0] / h, peaks[1] / h / h, peaks[2] / h / h / h];
            if !v.is_finite() || !a.is_finite() || !j.is_finite() {
                return Err("teaching spline derivatives are unrepresentable".into());
            }
            // Velocity and acceleration first, then bring the candidate under
            // the constant-rate jerk cap before checking the transitions.
            for (candidate, kind) in [
                (limits.velocity[axis] / v, Derivative::Velocity),
                (
                    limits.acceleration.sqrt() / a.sqrt(),
                    Derivative::Acceleration,
                ),
                (limits.jerk.cbrt() / j.cbrt(), Derivative::Jerk),
            ] {
                cap = cap.min(candidate);
                if candidate < global_speed {
                    global_speed = candidate;
                    limiting_interval = Some(LimitingInterval {
                        axis: axis + 1,
                        kind,
                        recorded_start_ms: segment.start * 1000.0,
                        recorded_end_ms: segment.end * 1000.0,
                    });
                }
            }
        }
        bounds.push(span_bounds);
        caps.push(cap);
    }
    if !global_speed.is_finite() || global_speed <= 0.0 {
        return Err("teaching replay time scale is unrepresentable".into());
    }
    let method = if limiting_interval.is_some() {
        Retiming::Global
    } else {
        Retiming::Requested
    };
    let build_global =
        |speed| {
            build_clock(
                path,
                &vec![speed; caps.len() + 1],
                requested,
                method,
                limiting_interval,
            )
            .filter(|clock| {
                clock.spans.iter().zip(&path.segments).zip(&bounds).all(
                    |((&span, segment), peaks)| {
                        segment.hold || composed_within_limits(span, peaks, limits)
                    },
                )
            })
        };
    // Adding a short span onto the elapsed clock can round its duration
    // down. Certify the constructed global clock as well as the local one.
    let global = build_global(global_speed).or_else(|| build_global(global_speed * (1.0 - 1e-7)));
    if method == Retiming::Requested {
        return global.ok_or_else(|| "teaching playback intervals are unrepresentable".into());
    }

    // Share rates at the knots and leave a little headroom on constrained
    // spans. A failed transition slows its faster end and therefore brakes
    // earlier on entry and recovers later on exit.
    let mut rates = vec![requested; caps.len() + 1];
    for (i, (segment, cap)) in path.segments.iter().zip(caps).enumerate() {
        if !segment.hold {
            let cap = if cap < requested {
                (0.98 * cap).max(global_speed)
            } else {
                cap
            };
            rates[i] = rates[i].min(cap);
            rates[i + 1] = rates[i + 1].min(cap);
        }
    }
    for _ in 0..16 {
        let Some(clock) = build_clock(path, &rates, requested, Retiming::Local, limiting_interval)
        else {
            break;
        };
        if global
            .as_ref()
            .is_some_and(|g| clock.duration >= g.duration * (1.0 - 1e-8))
        {
            break;
        }
        let mut admissible = true;
        for (i, (span, peaks)) in clock.spans.iter().zip(&bounds).enumerate() {
            if path.segments[i].hold || composed_within_limits(*span, peaks, limits) {
                continue;
            }
            admissible = false;
            // Read from the same candidate in both directions. A neighboring
            // update may already have lowered a shared rate in this pass.
            let faster = i + usize::from(span.end_speed > span.start_speed);
            let slower = 2 * i + 1 - faster;
            let reduced = rates[slower] + (rates[faster] - rates[slower]) * 0.25;
            rates[faster] = rates[faster].min(reduced);
        }
        if admissible {
            return Ok(clock);
        }
    }
    global.ok_or_else(|| "teaching playback intervals are unrepresentable".into())
}

fn build_clock(
    path: &Path,
    rates: &[f64],
    requested: f64,
    retiming: Retiming,
    limiting_interval: Option<LimitingInterval>,
) -> Option<PlaybackClock> {
    let mut spans = Vec::with_capacity(path.segments.len());
    let mut start = 0.0;
    for (segment, rates) in path.segments.iter().zip(rates.windows(2)) {
        let (from, to) = (rates[0], rates[1]);
        let mean = if segment.hold {
            requested
        } else {
            from + (to - from) * 0.5
        };
        let duration = (segment.end - segment.start) / mean;
        let end = start + duration;
        // Reject clocks that collapse or materially distort a short interval
        // when adding it after a long one.
        if !(end * 1000.0).is_finite()
            || end <= start
            || ((end - start) / duration - 1.0).abs() > 1e-8
        {
            return None;
        }
        let start_speed = from / mean;
        let end_speed = to / mean;
        // The derivative's quartic Bernstein coefficients are the two
        // repeated endpoint rates and 5 - 2(start_speed + end_speed).
        if !start_speed.is_finite()
            || !end_speed.is_finite()
            || start_speed < 0.0
            || end_speed < 0.0
            || start_speed + end_speed > 2.5
        {
            return None;
        }
        spans.push(ClockSpan {
            start,
            end,
            start_speed,
            end_speed,
        });
        start = end;
    }
    Some(PlaybackClock {
        spans,
        duration: start,
        retiming,
        limiting_interval,
    })
}

fn composed_within_limits(span: ClockSpan, peaks: &SpanBounds, limits: Limits) -> bool {
    let duration = span.end - span.start;
    let (rate, acceleration, jerk) = if span.start_speed == 1.0 && span.end_speed == 1.0 {
        (1.0 / duration, 0.0, 0.0)
    } else {
        let mut upper = [0.0_f64; 3];
        for (from, to) in [
            (span.start_speed, span.end_speed),
            (span.end_speed, span.start_speed),
        ] {
            let clock = ClockSpan {
                start_speed: from,
                end_speed: to,
                ..span
            };
            let (first, second, third) = derivatives(clock.coefficients());
            upper[0] = upper[0].max(peak_bound(&first).unwrap_or(f64::INFINITY));
            upper[1] = upper[1].max(peak_bound(&second).unwrap_or(f64::INFINITY));
            upper[2] = upper[2].max(peak_bound(&third).unwrap_or(f64::INFINITY));
        }
        (
            upper[0] / duration,
            upper[1] / duration / duration,
            upper[2] / duration / duration / duration,
        )
    };
    peaks.iter().enumerate().all(|(axis, &[v, a, j])| {
        let velocity = v * rate;
        let acceleration_bound = a * rate * rate + v * acceleration;
        let jerk_bound = j * rate * rate * rate + 3.0 * a * rate * acceleration + v * jerk;
        // Chain rule and Bernstein bounds cover both one-sided limits and
        // all interior samples, including extrema between serial writes.
        velocity <= limits.velocity[axis]
            && acceleration_bound <= limits.acceleration
            && jerk_bound <= limits.jerk
    })
}

/// The convex hull of Bernstein coefficients bounds the polynomial throughout
/// [0,1]. de Casteljau subdivision tightens this bound without relying on a time
/// grid, so narrow peaks between samples cannot violate the configured limits.
fn peak_bound(power: &[f64]) -> Result<f64, String> {
    let n = power.len() - 1;
    let magnitude = power.iter().map(|c| c.abs()).sum::<f64>();
    if !magnitude.is_finite() {
        return Err("teaching polynomial bound is unrepresentable".into());
    }
    if magnitude == 0.0 {
        return Ok(0.0);
    }
    let mut bernstein = [0.0; 5];
    for (k, value) in bernstein.iter_mut().enumerate().take(n + 1) {
        let mut ratio = 1.0;
        for (i, coefficient) in power.iter().enumerate().take(k + 1) {
            if i > 0 {
                ratio *= (k + 1 - i) as f64 / (n + 1 - i) as f64;
            }
            *value += ratio * coefficient;
        }
    }
    let mut lower: f64 = 0.0;
    let bound = subdivided_bound(bernstein, n, 0, &mut lower);
    Ok(bound + magnitude * (256.0 * f64::EPSILON))
}

fn subdivided_bound(b: [f64; 5], n: usize, depth: u8, lower: &mut f64) -> f64 {
    let upper = b[..=n].iter().map(|v| v.abs()).fold(0.0, f64::max);
    *lower = lower.max(b[0].abs()).max(b[n].abs());
    if upper <= *lower * (1.0 + 1e-8) || depth == 14 {
        return upper;
    }
    let mut work = b;
    let mut left = [0.0; 5];
    let mut right = [0.0; 5];
    left[0] = work[0];
    right[n] = work[n];
    for level in 1..=n {
        for i in 0..=n - level {
            work[i] = 0.5 * work[i] + 0.5 * work[i + 1];
        }
        left[level] = work[0];
        right[n - level] = work[n - level];
    }
    subdivided_bound(left, n, depth + 1, lower).max(subdivided_bound(right, n, depth + 1, lower))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn summary(side: &str) -> Summary {
        Summary {
            id: "test-trajectory".into(),
            name: "hand guided".into(),
            created_at_ms: 1234,
            side: side.into(),
            tcp: Pose {
                translation: [0.03, -0.02, 0.11],
                rotation: [0.0, 0.0, 0.0, 1.0],
            },
            duration_ms: 0,
            sample_count: 0,
            outcome: "completed".into(),
        }
    }

    fn recording(points: Vec<Point>) -> Trajectory {
        let mut summary = summary("right");
        summary.sample_count = points.len();
        summary.duration_ms = points.last().map_or(0, |point| point.t_ms);
        Trajectory { summary, points }
    }

    fn options(speed_scale: f64) -> PlaybackOptions {
        PlaybackOptions {
            speed_scale,
            smoothing_s: 0.0,
        }
    }

    fn close(actual: f64, expected: f64, tolerance: f64) {
        assert!(
            actual.is_finite() && (actual - expected).abs() <= tolerance,
            "actual={actual}, expected={expected}, tolerance={tolerance}"
        );
    }

    fn joints_close(actual: [f64; 7], expected: [f64; 7], tolerance: f64) {
        for i in 0..7 {
            close(actual[i], expected[i], tolerance);
        }
    }

    fn planned_time(program: &Program, recorded: f64) -> f64 {
        let index = program.path.segments.partition_point(|s| s.end < recorded);
        let segment = &program.path.segments[index];
        program.approach_duration()
            + program.clock.spans[index]
                .elapsed_at((recorded - segment.start) / (segment.end - segment.start))
    }

    fn sample_bits(actual: GuidanceSample, expected: GuidanceSample) {
        assert_eq!(actual.q.map(f64::to_bits), expected.q.map(f64::to_bits));
        assert_eq!(actual.stiffness.to_bits(), expected.stiffness.to_bits());
    }

    fn irregular() -> Trajectory {
        recording(
            [1000, 1011, 1047, 1100, 1280, 1300, 1590, 1850]
                .into_iter()
                .map(|t_ms| {
                    let t = (t_ms - 1000) as f64 / 1000.0;
                    Point {
                        t_ms,
                        q: std::array::from_fn(|j| (j as f64 + 1.0) * (0.04 * t + 0.02 * t * t)),
                    }
                })
                .collect(),
        )
    }

    #[test]
    fn guidance_enters_drag_then_latches_release_pose_without_a_step() {
        let mut guidance = Guidance::new([0.2; 7], 0.4);
        let initial = guidance.sample(0.0, [0.9; 7]);
        assert_eq!(initial.q, [0.2; 7]);
        assert_eq!(initial.stiffness, 1.0);
        assert!(initial.settled && !initial.dragging);

        guidance.set_drag(true, [0.9; 7], 1.0);
        sample_bits(guidance.sample(1.0, [0.9; 7]), initial);
        let entering = guidance.sample(1.2, [0.9; 7]);
        joints_close(entering.q, [0.55; 7], 1e-14);
        close(entering.stiffness, 0.5, 1e-14);
        assert!(!entering.settled && entering.dragging);
        let dragging = guidance.sample(1.5, [1.2; 7]);
        assert_eq!(dragging.q, [1.2; 7]);
        assert_eq!(dragging.stiffness, 0.0);
        assert!(dragging.settled && dragging.dragging);

        guidance.set_drag(false, [1.2; 7], 1.5);
        sample_bits(guidance.sample(1.5, [1.2; 7]), dragging);
        let leaving = guidance.sample(1.7, [1.8; 7]);
        assert_eq!(leaving.q, [1.2; 7]);
        close(leaving.stiffness, 0.5, 1e-14);
        assert!(!leaving.settled && !leaving.dragging);
        let held = guidance.sample(2.0, [4.0; 7]);
        assert_eq!(held.q, [1.2; 7]);
        assert_eq!(held.stiffness, 1.0);
        assert!(held.settled && !held.dragging);
    }

    #[test]
    fn guidance_mid_transition_reversals_and_held_repeats_are_continuous() {
        let mut guidance = Guidance::new([0.0; 7], 0.4);
        for (pressed, t, measured) in [
            (true, 0.0, 0.6),
            (false, 0.13, 0.7),
            (true, 0.21, 0.8),
            (false, 0.25, 0.9),
            (true, 0.31, 1.0),
            (false, 0.34, 1.1),
        ] {
            let before = guidance.sample(t, [measured; 7]);
            guidance.set_drag(pressed, [measured; 7], t);
            let after = guidance.sample(t, [measured; 7]);
            sample_bits(after, before);
            let next = guidance.sample(t + 1e-8, [measured; 7]);
            joints_close(next.q, after.q, 1e-12);
            close(next.stiffness, after.stiffness, 1e-12);

            let unmodified = guidance.clone();
            guidance.set_drag(pressed, [measured + 10.0; 7], t + 0.01);
            for time in [t + 0.02, t + 0.2, t + 0.5] {
                sample_bits(
                    guidance.sample(time, [measured; 7]),
                    unmodified.sample(time, [measured; 7]),
                );
            }
        }
        let held = guidance.sample(1.0, [2.0; 7]);
        assert_eq!(held.q, [1.1; 7]);
        assert_eq!(held.stiffness, 1.0);
        assert!(held.settled && !held.dragging);
    }

    #[test]
    fn recorder_keeps_all_chunks_timestamps_and_cheap_capture_clones() {
        let mut metadata = summary("left");
        metadata.sample_count = 999;
        metadata.duration_ms = 999;
        let mut recorder = Recorder::new(metadata);
        assert_eq!(recorder.sample_count(), 0);
        assert_eq!(recorder.duration_ms(), 0);
        let count = CHUNK_SIZE * 4 + 37;
        for i in 0..count {
            recorder.push(Point {
                t_ms: (i * 3) as u64,
                q: [i as f64; 7],
            });
        }
        recorder.push(Point {
            t_ms: 0,
            q: [-2.0; 7],
        });
        assert_eq!(recorder.sample_count(), count + 1);
        assert_eq!(recorder.duration_ms(), ((count - 1) * 3) as u64);
        let capture = recorder.finish("stopped");
        let clone = capture.clone();
        assert!(Arc::ptr_eq(
            capture.tail.as_ref().unwrap(),
            clone.tail.as_ref().unwrap()
        ));
        let trajectory = clone.trajectory();
        assert_eq!(trajectory.summary.side, "left");
        assert_eq!(trajectory.summary.outcome, "stopped");
        assert_eq!(trajectory.points.len(), count + 1);
        assert_eq!(trajectory.summary.sample_count, count + 1);
        for (i, point) in trajectory.points[..count].iter().enumerate() {
            assert_eq!(point.t_ms, (i * 3) as u64);
            assert_eq!(point.q, [i as f64; 7]);
        }
        assert_eq!(trajectory.points[count].q, [-2.0; 7]);
        assert_eq!(
            trajectory.points[count].t_ms,
            trajectory.points[count - 1].t_ms
        );
        drop(capture);
        assert_eq!(clone.trajectory(), trajectory);
    }

    #[test]
    fn irregular_timestamp_spline_is_interpolating_c2_and_keeps_interior_motion() {
        let model = Kinematics::load("right").unwrap();
        let data = irregular();
        let program = plan(
            &data,
            data.points[0].q,
            &model,
            MotionTuning::default(),
            options(1.0),
        )
        .unwrap();
        assert_eq!(program.approach_duration(), 0.0);
        for point in &data.points {
            let t = planned_time(&program, (point.t_ms - data.points[0].t_ms) as f64 / 1000.0);
            joints_close(program.sample(t).q, point.q, 1e-12);
        }
        for (pair, clock) in program
            .path
            .segments
            .windows(2)
            .zip(program.clock.spans.windows(2))
        {
            let before = pair[0].sample(
                1.0,
                clock[0].end_speed / (clock[0].end - clock[0].start),
                0.0,
            );
            let after = pair[1].sample(
                0.0,
                clock[1].start_speed / (clock[1].end - clock[1].start),
                0.0,
            );
            joints_close(before.q, after.q, 2e-12);
            joints_close(before.dq, after.dq, 2e-10);
            joints_close(before.ddq, after.ddq, 2e-8);
            assert!(after.dq.iter().any(|velocity| velocity.abs() > 1e-5));
        }
        assert_eq!(program.sample(0.0).dq, [0.0; 7]);
        assert_eq!(program.sample(0.0).ddq, [0.0; 7]);
        assert_eq!(program.sample(program.duration()).dq, [0.0; 7]);
        assert_eq!(program.sample(program.duration()).ddq, [0.0; 7]);
        // Irregular control/send reads do not change the absolute-time result.
        let at = program.duration() * 0.417;
        let expected = program.sample(at);
        for fraction in [0.1, 0.9001, 0.12, 0.011, 0.7, 1.4, -0.1] {
            program.sample(program.duration() * fraction);
            assert_eq!(
                program.sample(at).q.map(f64::to_bits),
                expected.q.map(f64::to_bits)
            );
            assert_eq!(
                program.sample(at).dq.map(f64::to_bits),
                expected.dq.map(f64::to_bits)
            );
        }
    }

    #[test]
    fn duplicate_timestamps_use_latest_q_without_losing_raw_capture() {
        let model = Kinematics::load("right").unwrap();
        let mut recorder = Recorder::new(summary("right"));
        for (t_ms, q) in [(0, 0.1), (13, 0.2), (13, 0.3), (80, 0.4)] {
            recorder.push(Point { t_ms, q: [q; 7] });
        }
        let data = recorder.finish("completed").trajectory();
        assert_eq!(data.points.len(), 4);
        let program = plan(
            &data,
            [0.1; 7],
            &model,
            MotionTuning::default(),
            options(1.0),
        )
        .unwrap();
        assert_eq!(program.path.segments.len(), 2);
        let knot_time = planned_time(&program, 0.013);
        joints_close(program.sample(knot_time).q, [0.3; 7], 1e-12);
    }

    #[test]
    fn smoothing_is_offline_adjustable_and_zero_preserves_every_knot() {
        let model = Kinematics::load("right").unwrap();
        let data = recording(
            (0..61)
                .map(|i| Point {
                    t_ms: i * 20,
                    q: [0.001 * i as f64 + if i % 2 == 0 { 0.006 } else { -0.006 }; 7],
                })
                .collect(),
        );
        let raw = plan(
            &data,
            data.points[0].q,
            &model,
            MotionTuning::default(),
            options(1.0),
        )
        .unwrap();
        let smoothed = plan(
            &data,
            data.points[0].q,
            &model,
            MotionTuning::default(),
            PlaybackOptions {
                smoothing_s: 0.12,
                ..options(1.0)
            },
        )
        .unwrap();
        let mut roughness_raw = 0.0;
        let mut roughness_smoothed = 0.0;
        for point in &data.points {
            let t = point.t_ms as f64 / 1000.0;
            joints_close(raw.path.sample(t, 1.0).q, point.q, 1e-12);
        }
        for i in 1..data.points.len() - 1 {
            let at = |offset: isize| (i as isize + offset) as f64 * 0.02;
            let second = |path: &Path| {
                path.sample(at(-1), 1.0).q[0] - 2.0 * path.sample(at(0), 1.0).q[0]
                    + path.sample(at(1), 1.0).q[0]
            };
            roughness_raw += second(&raw.path).powi(2);
            roughness_smoothed += second(&smoothed.path).powi(2);
        }
        assert!(roughness_smoothed < roughness_raw * 0.05);
        assert_eq!(smoothed.path.first(), data.points[0].q);
        assert_eq!(smoothed.path.terminal, data.points.last().unwrap().q);
        assert_eq!(data.points.len(), 61);
        let stronger = plan(
            &data,
            data.points[0].q,
            &model,
            MotionTuning::default(),
            PlaybackOptions {
                smoothing_s: f64::MAX,
                ..options(1.0)
            },
        )
        .unwrap();
        close(stronger.path.sample(0.6, 1.0).q[0], 0.036, 1e-12);
    }

    #[test]
    fn dense_hand_recording_does_not_slow_the_whole_path_for_encoder_steps() {
        let model = Kinematics::load("right").unwrap();
        let data = recording(
            (0..=414)
                .map(|i| {
                    let u = ((i as f64 - 80.0) / 260.0).clamp(0.0, 1.0);
                    let intended = 0.05 * ease(u);
                    let encoder_step = 0.0002;
                    let quantized = (intended / encoder_step).round() * encoder_step;
                    let perturbation = if i % 2 == 0 { 0.0005 } else { -0.0005 };
                    Point {
                        t_ms: i * 10 + u64::from(i % 7 == 1) * 3,
                        q: std::array::from_fn(|axis| {
                            if axis == 1 {
                                quantized + perturbation
                            } else {
                                0.0
                            }
                        }),
                    }
                })
                .collect(),
        );
        let q = data.points[0].q;
        let program = plan(
            &data,
            q,
            &model,
            MotionTuning::default(),
            PlaybackOptions::default(),
        )
        .unwrap();
        let duration = program.duration();
        assert!(
            (4.14..=4.50).contains(&duration),
            "a 4.14 s recording took {duration:.3} s"
        );
        let mid = program.sample(duration * (210.0 / 414.0)).q[1];
        close(mid, 0.025, 0.003);
        assert_eq!(program.sample(0.0).q, q);
        assert_eq!(program.sample(duration).q, data.points.last().unwrap().q);
        dynamics_ratios(&program);
    }

    #[test]
    fn repeated_encoder_counts_at_50_hz_keep_a_one_second_motion_continuous() {
        let model = Kinematics::load("right").unwrap();
        let plan_capture = |quantized: bool| {
            let data = recording(
                (0..=50)
                    .map(|i| {
                        let mut q = [0.0; 7];
                        q[1] = if quantized {
                            (i / 2) as f64 * 0.001
                        } else {
                            i as f64 * 0.0005
                        };
                        Point { t_ms: i * 20, q }
                    })
                    .collect(),
            );
            plan(
                &data,
                data.points[0].q,
                &model,
                MotionTuning::default(),
                PlaybackOptions::default(),
            )
            .unwrap()
        };
        let quantized = plan_capture(true);
        let reference = plan_capture(false);
        assert!(
            quantized.duration() < 1.4 && quantized.duration() < 1.15 * reference.duration(),
            "one second of quantized motion took {:.3} s versus {:.3} s",
            quantized.duration(),
            reference.duration(),
        );
        assert!(quantized.path.segments.iter().all(|segment| !segment.hold));
        for tick in 1..50 {
            let recorded = tick as f64 * 0.02;
            let sample = quantized.sample(planned_time(&quantized, recorded));
            assert!(sample.dq[1] > 0.0, "stopped at recorded time {recorded}");
        }
        assert_eq!(quantized.sample(quantized.duration()).q[1], 0.025);
        dynamics_ratios(&quantized);
    }

    #[test]
    fn sparse_equal_counts_need_a_full_hold_interval() {
        let model = Kinematics::load("right").unwrap();
        for gap in [99, 100] {
            let data = recording(
                [(230, 0.0), (330, 0.01), (330 + gap, 0.01), (530, 0.02)]
                    .into_iter()
                    .map(|(t_ms, q)| Point { t_ms, q: [q; 7] })
                    .collect(),
            );
            let program = plan(
                &data,
                [0.0; 7],
                &model,
                MotionTuning::default(),
                options(2.0),
            )
            .unwrap();
            let holds: Vec<_> = program.path.segments.iter().filter(|s| s.hold).collect();
            assert_eq!(holds.len(), usize::from(gap == 100));
            if let [hold] = holds.as_slice() {
                let start = planned_time(&program, hold.start);
                let end = planned_time(&program, hold.end);
                close(end - start, 0.05, 1e-14);
                let sample = program.sample((start + end) * 0.5);
                assert_eq!(sample.q, [0.01; 7]);
                assert_eq!(sample.dq, [0.0; 7]);
                assert_eq!(sample.ddq, [0.0; 7]);
            }
        }
    }

    #[test]
    fn bernstein_peak_bounds_enclose_between_sample_extrema_and_are_tight() {
        for (power, exact) in [
            (vec![0.0, 0.0, 30.0, -60.0, 30.0], 1.875),
            (vec![0.0, 60.0, -180.0, 120.0], 10.0 / 3.0_f64.sqrt()),
            (vec![60.0, -360.0, 360.0], 60.0),
        ] {
            let bound = peak_bound(&power).unwrap();
            assert!(bound >= exact);
            assert!(bound <= exact * (1.0 + 1e-6));
        }
        for power in [
            vec![0.06, -4.0, 15.0, -20.0, 10.0],
            vec![0.25, -1.0, 1.0],
            vec![1.0, -12.0, 37.0, -45.0, 19.0],
        ] {
            for scale in [1e-80, 1.0, 1e80] {
                let c: Vec<f64> = power.iter().map(|v| v * scale).collect();
                let bound = peak_bound(&c).unwrap();
                let mut observed: f64 = 0.0;
                for i in 0..=10_000 {
                    observed = observed.max(polynomial(&c, i as f64 / 10_000.0).abs());
                }
                assert!(bound >= observed, "bound={bound}, observed={observed}");
                assert!(bound <= observed * (1.0 + 1e-5));
            }
        }
    }

    fn dynamics_ratios(program: &Program) -> [f64; 3] {
        let mut ratios = [0.0_f64; 3];
        for (segment, span) in program.path.segments.iter().zip(&program.clock.spans) {
            let duration = span.end - span.start;
            for tick in 0..=1000 {
                let x = tick as f64 / 1000.0;
                let (u, v, a, j) = span.progress(x);
                let (v, a, j) = (
                    v / duration,
                    a / duration / duration,
                    j / duration / duration / duration,
                );
                let sample = segment.sample(u, v, a);
                let sent =
                    program.sample(program.approach_duration() + lerp(span.start, span.end, x));
                joints_close(sent.q, sample.q, 2e-10);
                for (axis, c) in segment.coefficients.iter().enumerate() {
                    let (first, second, third) = derivatives(*c);
                    let jerk = polynomial(&third, u) * v.powi(3)
                        + 3.0 * polynomial(&second, u) * v * a
                        + polynomial(&first, u) * j;
                    assert!(
                        [sent.q[axis], sent.dq[axis], sent.ddq[axis], jerk]
                            .iter()
                            .all(|v| v.is_finite())
                    );
                    ratios[0] =
                        ratios[0].max(sample.dq[axis].abs() / program.limits.velocity[axis]);
                    ratios[1] = ratios[1].max(sample.ddq[axis].abs() / program.limits.acceleration);
                    ratios[2] = ratios[2].max(jerk.abs() / program.limits.jerk);
                    assert!(sent.dq[axis].abs() <= program.limits.velocity[axis]);
                    assert!(sent.ddq[axis].abs() <= program.limits.acceleration);
                }
            }
        }
        for ratio in ratios {
            assert!(ratio <= 1.0, "dynamics ratio={ratio}");
        }
        ratios
    }

    #[test]
    fn local_clock_preserves_geometry_and_recovers_requested_speed_after_a_spike() {
        let model = Kinematics::load("right").unwrap();
        let data = recording(
            (0..=20)
                .map(|i| {
                    let mut q = [0.0; 7];
                    q[1] = i as f64 * 0.015 + if i == 10 { 0.15 } else { 0.0 };
                    Point {
                        t_ms: 3000 + i * 1000,
                        q,
                    }
                })
                .collect(),
        );
        let program = plan(
            &data,
            [0.0; 7],
            &model,
            MotionTuning::default(),
            options(2.0),
        )
        .unwrap();
        assert_eq!(program.clock.retiming, Retiming::Local);
        let limit = program.clock.limiting_interval.unwrap();
        assert_eq!(limit.axis, 2);
        assert!((8000.0..=11000.0).contains(&limit.recorded_start_ms));
        close(planned_time(&program, 5.0), 2.5, 1e-12);
        close(
            planned_time(&program, 20.0) - planned_time(&program, 15.0),
            2.5,
            1e-12,
        );
        assert!(planned_time(&program, 11.0) - planned_time(&program, 9.0) > 1.15);
        for i in 0..=400 {
            let recorded = i as f64 / 20.0;
            let actual = program.sample(planned_time(&program, recorded));
            joints_close(actual.q, program.path.sample(recorded, 1.0).q, 1e-12);
        }
        dynamics_ratios(&program);
        for (segments, clock) in program
            .path
            .segments
            .windows(2)
            .zip(program.clock.spans.windows(2))
        {
            let before_rate = clock[0].end_speed / (clock[0].end - clock[0].start);
            let after_rate = clock[1].start_speed / (clock[1].end - clock[1].start);
            close(
                before_rate * (segments[0].end - segments[0].start),
                after_rate * (segments[1].end - segments[1].start),
                1e-12,
            );
            let before = segments[0].sample(1.0, before_rate, 0.0);
            let after = segments[1].sample(0.0, after_rate, 0.0);
            joints_close(before.q, after.q, 1e-12);
            joints_close(before.dq, after.dq, 1e-12);
            joints_close(before.ddq, after.ddq, 1e-12);
        }
        for span in &program.clock.spans {
            let time = lerp(span.start, span.end, 0.31);
            let dt = (span.end - span.start) * 1e-5;
            let (before, at, after) = (
                program.sample(time - dt),
                program.sample(time),
                program.sample(time + dt),
            );
            close((after.q[1] - before.q[1]) / (2.0 * dt), at.dq[1], 1e-7);
            close((after.dq[1] - before.dq[1]) / (2.0 * dt), at.ddq[1], 1e-7);
            assert!(((after.ddq[1] - before.ddq[1]) / (2.0 * dt)).abs() <= program.limits.jerk);
        }
    }

    #[test]
    fn slow_motion_on_both_sides_keeps_the_exact_recorded_hold_and_short_recording_span() {
        let model = Kinematics::load("right").unwrap();
        let data = recording(
            [(230, 0.0), (240, 0.1), (430, 0.1), (630, 0.1), (640, -0.04)]
                .into_iter()
                .map(|(t_ms, q)| Point { t_ms, q: [q; 7] })
                .collect(),
        );
        let mut program = plan(
            &data,
            [0.0; 7],
            &model,
            MotionTuning::default(),
            PlaybackOptions {
                smoothing_s: 0.12,
                ..options(2.0)
            },
        )
        .unwrap();
        assert!(matches!(
            program.clock.retiming,
            Retiming::Local | Retiming::Global
        ));
        let before = planned_time(&program, 0.01);
        let after = planned_time(&program, 0.4);
        close(after - before, 0.195, 1e-14);
        for i in 0..=20 {
            let sample = program.sample(lerp(before, after, i as f64 / 20.0));
            joints_close(sample.q, [0.1; 7], 1e-12);
            joints_close(sample.dq, [0.0; 7], 1e-12);
            joints_close(sample.ddq, [0.0; 7], 1e-12);
        }
        assert!(before > 0.005 && program.duration() - after > 0.005);
        dynamics_ratios(&program);
        let anchor = [0.2; 7];
        program.rebase_approach(anchor).unwrap();
        assert_eq!(program.approach_origin(), anchor);
        let preview = program.preview(&model).unwrap();
        assert_eq!(preview.recorded_duration_ms, Some(410.0));
        let map = preview.recorded_time_map.unwrap();
        let hold = &map[1];
        close(hold.recorded_end_ms, 400.0, 1e-12);
        close(hold.playback_end_ms - map[0].playback_end_ms, 195.0, 1e-10);
        for point in preview.points {
            joints_close(point.joints, program.sample(point.t_ms / 1000.0).q, 1e-11);
        }
    }

    #[test]
    fn uniform_retiming_respects_motion_tuning_and_urdf_without_an_extra_cap() {
        let model = Kinematics::load("right").unwrap();
        let data = recording(
            [0, 7, 50, 58, 190, 400, 437, 780]
                .into_iter()
                .enumerate()
                .map(|(i, t_ms)| Point {
                    t_ms,
                    q: std::array::from_fn(|j| (i as f64 * 0.8 + j as f64 * 0.4).sin() * 0.07),
                })
                .collect(),
        );
        let tuning = MotionTuning {
            joint_speed: 0.037,
            acceleration: 0.11,
            jerk: 0.43,
        };
        let program = plan(&data, data.points[0].q, &model, tuning, options(50.0)).unwrap();
        assert!(program.effective_speed_scale() < 50.0);
        let ratios = dynamics_ratios(&program);
        assert!(ratios.into_iter().fold(0.0, f64::max) > 0.999);

        let slow_data = recording(vec![
            Point {
                t_ms: 0,
                q: [0.0; 7],
            },
            Point {
                t_ms: 1_000_000,
                q: [0.0001; 7],
            },
        ]);
        let unrestricted = plan(&slow_data, [0.0; 7], &model, tuning, options(1000.0)).unwrap();
        assert_eq!(unrestricted.effective_speed_scale(), 1000.0);
        close(unrestricted.duration(), 1.0, 1e-14);
        dynamics_ratios(&unrestricted);

        let urdf_tuning = MotionTuning {
            joint_speed: 1000.0,
            acceleration: 1e12,
            jerk: 1e18,
        };
        let urdf = plan(&slow_data, [0.0; 7], &model, urdf_tuning, options(1e9)).unwrap();
        assert_eq!(urdf.limits.velocity, model.speed_limits());
        assert_eq!(urdf.clock.retiming, Retiming::Global);
        let constraint = urdf.clock.limiting_interval.unwrap();
        assert!(matches!(constraint.kind, Derivative::Velocity));
        assert_eq!(constraint.recorded_start_ms, 0.0);
        assert_eq!(constraint.recorded_end_ms, 1_000_000.0);
        assert!(dynamics_ratios(&urdf)[0] > 0.999);

        let slower = plan(&slow_data, [0.0; 7], &model, tuning, options(0.25)).unwrap();
        assert_eq!(slower.effective_speed_scale(), 0.25);
        close(slower.duration(), 4000.0, 1e-12);
        joints_close(slower.sample(2000.0).q, unrestricted.sample(0.5).q, 1e-15);
    }

    #[test]
    fn approach_rebase_starts_at_passed_anchor_and_shares_the_fitted_path() {
        fn send_sync<T: Send + Sync>() {}
        send_sync::<Program>();
        let model = Kinematics::load("right").unwrap();
        let data = irregular();
        let original = plan(
            &data,
            [0.0; 7],
            &model,
            MotionTuning::default(),
            options(1.0),
        )
        .unwrap();
        let mut rebased = original.clone();
        let anchor = [0.5, -0.3, 0.2, -0.1, 0.08, -0.04, 0.01];
        rebased.rebase_approach(anchor).unwrap();
        assert!(Arc::ptr_eq(&original.path, &rebased.path));
        assert_eq!(
            original.path.segments.as_ptr(),
            rebased.path.segments.as_ptr()
        );
        assert_eq!(rebased.sample(0.0).q, anchor);
        assert_eq!(rebased.sample(-1.0).q, anchor);
        assert_eq!(original.sample(0.0).q, [0.0; 7]);
        assert_eq!(rebased.path_duration, original.path_duration);
        assert_eq!(
            rebased.effective_speed_scale(),
            original.effective_speed_scale()
        );
        assert_eq!(
            rebased.sample(rebased.approach_duration()).q,
            data.points[0].q
        );
        assert_eq!(rebased.sample(rebased.approach_duration()).dq, [0.0; 7]);
        assert_eq!(rebased.sample(rebased.approach_duration()).ddq, [0.0; 7]);
        for tick in 0..=1000 {
            let t = rebased.approach_duration() * tick as f64 / 1000.0;
            let sample = rebased.sample(t);
            let u = t / rebased.approach_duration();
            for (j, anchor) in anchor.into_iter().enumerate() {
                let jerk = (data.points[0].q[j] - anchor)
                    / rebased.approach_duration()
                    / rebased.approach_duration()
                    / rebased.approach_duration()
                    * (60.0 - 360.0 * u + 360.0 * u * u);
                assert!(sample.dq[j].abs() <= rebased.limits.velocity[j]);
                assert!(sample.ddq[j].abs() <= rebased.limits.acceleration);
                assert!(jerk.abs() <= rebased.limits.jerk);
            }
        }
        let old_origin = rebased.sample(0.0).q;
        assert!(rebased.rebase_approach([f64::NAN; 7]).is_err());
        assert_eq!(rebased.sample(0.0).q, old_origin);
    }

    #[test]
    fn one_point_stationary_and_repeated_timestamp_pose_captures_are_valid() {
        let model = Kinematics::load("right").unwrap();
        let single = recording(vec![Point {
            t_ms: 0,
            q: [0.2; 7],
        }]);
        let program = plan(
            &single,
            [0.0; 7],
            &model,
            MotionTuning::default(),
            options(2.0),
        )
        .unwrap();
        assert!(program.duration() > 0.0);
        assert_eq!(program.duration(), program.approach_duration());
        assert_eq!(program.sample(program.duration()).q, [0.2; 7]);
        let stationary = recording(vec![
            Point {
                t_ms: 0,
                q: [0.2; 7],
            },
            Point {
                t_ms: 1,
                q: [0.2; 7],
            },
            Point {
                t_ms: 3000,
                q: [0.2; 7],
            },
        ]);
        let program = plan(
            &stationary,
            [0.2; 7],
            &model,
            MotionTuning::default(),
            options(17.0),
        )
        .unwrap();
        assert_eq!(program.effective_speed_scale(), 17.0);
        close(program.duration(), 3.0 / 17.0, 1e-14);
        for t in [0.0, 1e-8, 0.1, 0.2, f64::INFINITY, f64::NAN] {
            let sample = program.sample(t);
            assert_eq!(sample.q, [0.2; 7]);
            assert_eq!(sample.dq, [0.0; 7]);
            assert_eq!(sample.ddq, [0.0; 7]);
        }
        let repeated = recording(vec![
            Point {
                t_ms: 4,
                q: [0.1; 7],
            },
            Point {
                t_ms: 4,
                q: [0.3; 7],
            },
        ]);
        let program = plan(
            &repeated,
            [0.3; 7],
            &model,
            MotionTuning::default(),
            options(1.0),
        )
        .unwrap();
        assert_eq!(program.duration(), 0.0);
        assert_eq!(program.sample(0.0).q, [0.3; 7]);
        assert_eq!(program.sample(0.1).q, [0.3; 7]);
    }

    #[test]
    fn preview_uses_real_program_joints_tcp_and_both_phases_for_both_arms() {
        for side in ["right", "left"] {
            let model = Kinematics::load(side).unwrap();
            let mut data = irregular();
            data.summary.side = side.into();
            let origin = [-0.1; 7];
            let program =
                plan(&data, origin, &model, MotionTuning::default(), options(0.7)).unwrap();
            let preview = program.preview(&model).unwrap();
            assert_eq!(program.side(), side);
            assert_eq!(program.trajectory_id(), data.summary.id);
            assert_eq!(preview.origin, origin);
            assert_eq!(preview.tcp, data.summary.tcp);
            assert_eq!(preview.trajectory_id, data.summary.id);
            assert_eq!(preview.points[0].joints, origin);
            assert_eq!(preview.points[0].phase, "approach");
            assert_eq!(preview.points.last().unwrap().phase, "path");
            joints_close(
                preview.points.last().unwrap().joints,
                data.points.last().unwrap().q,
                1e-12,
            );
            assert!(
                preview
                    .points
                    .iter()
                    .any(|point| point.phase == "approach" && point.t_ms > 0.0)
            );
            assert!(preview.points.iter().any(|point| point.phase == "path"));
            for point in &preview.points {
                let expected = program.sample(point.t_ms / 1000.0);
                joints_close(point.joints, expected.q, 1e-11);
                let expected_tcp = model
                    .fk(&point.joints, &data.summary.tcp)
                    .unwrap()
                    .translation;
                for (actual, expected) in point.tcp.into_iter().zip(expected_tcp) {
                    close(actual, expected, 1e-13);
                }
            }
            close(
                preview.points.last().unwrap().t_ms,
                preview.duration_ms,
                1e-9,
            );
        }
    }

    #[test]
    fn validation_checks_finite_data_and_signs_without_pose_or_speed_caps() {
        let model = Kinematics::load("right").unwrap();
        let mut data = irregular();
        assert!(
            plan(
                &recording(Vec::new()),
                [0.0; 7],
                &model,
                MotionTuning::default(),
                options(1.0)
            )
            .is_err()
        );
        for speed in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(
                PlaybackOptions {
                    speed_scale: speed,
                    smoothing_s: 0.0
                }
                .validate()
                .is_err()
            );
        }
        for smoothing in [-1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(
                PlaybackOptions {
                    speed_scale: 1.0,
                    smoothing_s: smoothing
                }
                .validate()
                .is_err()
            );
        }
        for speed in [1e-12, 1.0, 1000.0, f64::MAX] {
            for smoothing in [0.0, 0.12, f64::MAX] {
                let options = PlaybackOptions {
                    speed_scale: speed,
                    smoothing_s: smoothing,
                };
                assert!(options.validate().is_ok());
                assert!(plan(&data, [0.0; 7], &model, MotionTuning::default(), options).is_ok());
            }
        }
        let outside = recording(vec![Point {
            t_ms: 0,
            q: [1000.0; 7],
        }]);
        let uncapped = plan(
            &outside,
            [999.0; 7],
            &model,
            MotionTuning::default(),
            options(1.0),
        )
        .unwrap();
        assert_eq!(uncapped.sample(uncapped.duration()).q, [1000.0; 7]);
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            data.points[2].q[3] = value;
            assert!(
                plan(
                    &data,
                    [0.0; 7],
                    &model,
                    MotionTuning::default(),
                    options(1.0)
                )
                .is_err()
            );
        }
        data.points[2].q[3] = 0.1;
        assert!(
            plan(
                &data,
                [f64::NAN; 7],
                &model,
                MotionTuning::default(),
                options(1.0)
            )
            .is_err()
        );
        let defaults: PlaybackOptions = serde_json::from_str("{}").unwrap();
        assert_eq!(defaults.speed_scale, 1.0);
        assert_eq!(defaults.smoothing_s, 0.12);
        let partial: PlaybackOptions = serde_json::from_str("{\"speed_scale\":2.5}").unwrap();
        assert_eq!(partial.speed_scale, 2.5);
        assert_eq!(partial.smoothing_s, 0.12);
    }
}
