//! Offline low-speed calibration candidates, trajectories, and measurements.

use crate::{
    friction,
    kinematics::{Kinematics, ToolPayload},
    tuning::ServoTuning,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    /// Screen and independently confirm candidates using measured velocity ripple.
    pub auto_optimize: bool,
    pub axis: Option<usize>,
    pub excursion: f64,
    pub speed: f64,
    /// Empty uses three speed levels around `speed`; these are test settings,
    /// not a second set of hardware motion limits.
    pub speeds: Vec<f64>,
    /// None derives the compensation budget from the recorded effort residual.
    pub max_friction: Option<f64>,
    pub cartesian: Option<Arc<crate::calibration_path::CartesianProgram>>,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            auto_optimize: false,
            axis: None,
            excursion: 16.0f64.to_radians(),
            speed: 2.0f64.to_radians(),
            speeds: Vec::new(),
            max_friction: None,
            cartesian: None,
        }
    }
}

fn validate_settings(settings: &Settings) -> Result<(), String> {
    if settings.axis.is_some_and(|axis| axis >= 7) {
        return Err("校准关节必须为 0..6".into());
    }
    for (name, value) in [("excursion", settings.excursion), ("speed", settings.speed)] {
        if !value.is_finite() || value <= 0.0 {
            return Err(format!("校准 {name} 必须为正数"));
        }
    }
    if speeds(settings).iter().any(|v| !v.is_finite() || *v <= 0.0) {
        return Err("校准试验速度必须为可表示的正数".into());
    }
    if settings
        .max_friction
        .is_some_and(|v| !v.is_finite() || v < 0.0)
    {
        return Err("摩擦试验参数无效".into());
    }
    Ok(())
}

pub fn validate(settings: &Settings, baseline: &ServoTuning) -> Result<(), String> {
    validate_settings(settings)?;
    if let Some(path) = &settings.cartesian
        && (path.origin.iter().any(|v| !v.is_finite())
            || !path.amplitude.is_finite()
            || path.amplitude < 0.0
            || !path.speed.is_finite()
            || path.speed <= 0.0
            || path.segments.iter().any(|s| {
                s.axis > 2 || !s.offset.is_finite() || s.offset.abs() > path.amplitude + 1e-9
            }))
    {
        return Err("末端测试轨迹参数无效".into());
    }
    baseline.validate()
}

pub fn speeds(settings: &Settings) -> Vec<f64> {
    if settings.speeds.is_empty() {
        vec![settings.speed / 2.0, settings.speed, settings.speed * 2.0]
    } else {
        settings.speeds.clone()
    }
}

/// Raw feedback only: gravity, derivatives and parameter fitting run off-thread.
#[derive(Clone, Copy, Debug)]
pub struct Observation {
    pub axis: usize,
    pub at_us: u64,
    pub position: [f64; 7],
    pub velocity: f64,
    pub effort: f64,
    group: (usize, usize),
    holding: bool,
    reference_velocity: Option<f64>,
    reference_neighbors: [Option<f64>; 2],
    neighbors: [(u64, f64); 2],
}

impl Observation {
    pub fn new(axis: usize, at_us: u64, position: [f64; 7], velocity: f64, effort: f64) -> Self {
        Self {
            axis,
            at_us,
            position,
            velocity,
            effort,
            group: (0, 0),
            holding: false,
            reference_velocity: None,
            reference_neighbors: [None; 2],
            neighbors: [(at_us, velocity); 2],
        }
    }

    pub fn holding(mut self) -> Self {
        self.holding = true;
        self
    }

    pub fn with_reference_velocity(mut self, velocity: f64) -> Self {
        self.reference_velocity = velocity.is_finite().then_some(velocity);
        self
    }

    fn steady(&self, peak_speed: f64) -> Option<bool> {
        let reference = self.reference_velocity?;
        let [before, after] = self.reference_neighbors;
        let (before, after) = (before?, after?);
        Some(
            reference.abs() > ROUND_OFF
                && reference.abs() >= 0.90 * peak_speed
                && reference.signum() == self.velocity.signum()
                && (before - reference).abs() <= 0.05 * reference.abs()
                && (after - reference).abs() <= 0.05 * reference.abs(),
        )
    }

    fn acceleration_and_weight(&self) -> Option<(f64, f64)> {
        let [(before_at, before_velocity), (after_at, after_velocity)] = self.neighbors;
        if self.holding
            || self.at_us.checked_sub(before_at)? > WINDOW_US
            || after_at.checked_sub(self.at_us)? > WINDOW_US
        {
            return None;
        }
        let dt = after_at.checked_sub(before_at)? as f64 / 1_000_000.0;
        (dt > 0.0).then(|| ((after_velocity - before_velocity) / dt, dt))
    }
}

/// Preserve original neighboring feedback before any recording subsampling.
/// One pending sample supplies the central derivative without extra I/O or a
/// scan of retained data on the control thread.
pub struct ObservationRecording {
    samples: Recording<Observation>,
    pending: Option<((usize, usize), Observation)>,
}

impl ObservationRecording {
    pub fn new(budget: usize, groups: usize) -> Self {
        Self {
            samples: Recording::new(budget, groups),
            pending: None,
        }
    }

    pub fn push(&mut self, group: (usize, usize), mut sample: Observation) {
        sample.group = group;
        if let Some((previous_group, mut previous)) = self.pending.take() {
            if previous_group == group
                && previous.holding == sample.holding
                && sample.at_us > previous.at_us
            {
                previous.neighbors[1] = (sample.at_us, sample.velocity);
                sample.neighbors[0] = (previous.at_us, previous.velocity);
                previous.reference_neighbors[1] = sample.reference_velocity;
                sample.reference_neighbors[0] = previous.reference_velocity;
            }
            self.samples.push(previous_group, previous);
        }
        self.pending = Some((group, sample));
    }

    /// Keep the final observed sample; a later frame starts its own derivative window.
    pub fn break_window(&mut self) {
        if let Some((group, sample)) = self.pending.take() {
            self.samples.push(group, sample);
        }
    }

    pub fn into_samples(mut self) -> Vec<Observation> {
        self.break_window();
        self.samples.into_samples()
    }
}

/// Share a recording budget across the program's trials (or movement legs).
/// Reservoir replacement is O(1) per capture and keeps each group's endpoints.
/// Sorting and serialization belong to the analysis/database workers.
pub struct Recording<T> {
    samples: Vec<T>,
    quota: usize,
    group: Option<(usize, usize)>,
    start: usize,
    seen: usize,
    captured: usize,
    random: u64,
}

impl<T> Recording<T> {
    pub fn new(budget: usize, groups: usize) -> Self {
        Self {
            samples: Vec::with_capacity(budget),
            quota: budget / groups.max(1),
            group: None,
            start: 0,
            seen: 0,
            captured: 0,
            random: 0,
        }
    }

    pub fn push(&mut self, group: (usize, usize), sample: T) {
        if self.group != Some(group) {
            self.group = Some(group);
            self.start = self.samples.len();
            self.seen = 0;
        }
        self.seen += 1;
        self.captured += 1;
        let retained = self.samples.len() - self.start;
        if retained < self.quota {
            self.samples.push(sample);
        } else if retained > 0 {
            let previous = std::mem::replace(self.samples.last_mut().unwrap(), sample);
            if retained > 2 {
                // The previous endpoint now joins the interior reservoir.
                self.random = self.random.wrapping_add(0x9e3779b97f4a7c15);
                let mut random = self.random;
                random = (random ^ (random >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
                random = (random ^ (random >> 27)).wrapping_mul(0x94d049bb133111eb);
                let slot = ((random ^ (random >> 31)) % (self.seen as u64 - 2)) as usize;
                if slot < retained - 2 {
                    self.samples[self.start + 1 + slot] = previous;
                }
            }
        }
    }

    pub fn last(&self) -> Option<&T> {
        self.samples.last()
    }

    pub fn len(&self) -> usize {
        self.samples.len()
    }

    pub fn captured(&self) -> usize {
        self.captured
    }

    pub fn into_samples(self) -> Vec<T> {
        self.samples
    }
}

pub fn identify(
    observations: &[Observation],
    model: &Kinematics,
    settings: &Settings,
    baseline: &ServoTuning,
) -> Vec<friction::Identification> {
    identify_observations(observations, model, settings, baseline, None, false)
}

pub fn identify_with_payload(
    observations: &[Observation],
    model: &Kinematics,
    settings: &Settings,
    baseline: &ServoTuning,
    payload: Option<&ToolPayload>,
) -> Vec<friction::Identification> {
    identify_observations(
        observations,
        model,
        settings,
        baseline,
        payload,
        settings.auto_optimize,
    )
}

fn identify_observations(
    observations: &[Observation],
    model: &Kinematics,
    settings: &Settings,
    baseline: &ServoTuning,
    payload: Option<&ToolPayload>,
    validate_trip: bool,
) -> Vec<friction::Identification> {
    let axes = settings
        .axis
        .map_or_else(|| (0..7).collect(), |axis| vec![axis]);
    let payload = payload.copied().unwrap_or_default();
    axes.into_iter()
        .map(|axis| {
            let mut data: Vec<_> = observations
                .iter()
                .filter(|s| s.axis == axis)
                .filter_map(|s| {
                    model
                        .gravity_with_payload(&s.position, payload)
                        .ok()
                        .map(|gravity| (*s, s.effort - gravity[axis]))
                })
                .collect();
            data.sort_unstable_by_key(|(s, _)| s.at_us);
            let mut peak_speeds = BTreeMap::<_, f64>::new();
            for (observation, _) in &data {
                if let Some(velocity) = observation.reference_velocity {
                    let peak = peak_speeds.entry(observation.group).or_default();
                    *peak = peak.max(velocity.abs());
                }
            }
            let samples: Vec<_> = data
                .iter()
                .filter_map(|(s, effort)| {
                    let (acceleration, weight) = s.acceleration_and_weight()?;
                    let sample = friction::Sample {
                        velocity: s.velocity,
                        acceleration,
                        effort: *effort,
                        weight,
                    };
                    friction::valid_sample(&sample).then_some((s, sample))
                })
                .collect();
            // Each speed covers center → high → low → center. Reserve the last
            // complete trip that leaves an earlier speed available for fitting.
            let mut coverage = BTreeMap::<_, LegCoverage>::new();
            for &(observation, _) in &samples {
                coverage
                    .entry(observation.group)
                    .or_default()
                    .observe(observation.at_us, observation.position[axis]);
            }
            let trips: BTreeSet<_> = coverage
                .into_iter()
                .filter_map(|(group, observed)| observed.usable().then_some(group))
                .collect();
            let held_out = trips.iter().rev().find_map(|&(trial, leg)| {
                let start = leg - leg % 3;
                (validate_trip
                    && start > 0
                    && trips.range((trial, 0)..(trial, start)).next().is_some()
                    && (start..start + 3).all(|leg| trips.contains(&(trial, leg))))
                .then_some((trial, start / 3))
            });
            let mut training = Vec::new();
            let mut training_phases = friction::PhaseSamples::default();
            let mut validation_phases = friction::PhaseSamples::default();
            for (observation, sample) in samples {
                let (trial, leg) = observation.group;
                let steady = peak_speeds
                    .get(&observation.group)
                    .and_then(|&peak| observation.steady(peak));
                if held_out == Some((trial, leg / 3)) {
                    validation_phases.push(sample, steady);
                } else if validate_trip {
                    training_phases.push(sample, steady);
                } else {
                    training.push(sample);
                }
            }
            let budget = settings.max_friction.unwrap_or_else(|| {
                let available = if validate_trip {
                    &training_phases.steady
                } else {
                    &training
                };
                available
                    .iter()
                    .map(|s| s.effort.abs())
                    .filter(|e| e.is_finite())
                    .fold(0.0_f64, f64::max)
            });
            let scale = baseline.joints[axis].velocity_scale;
            let mut identified = if validate_trip {
                friction::identify_trials(axis, &training_phases, &validation_phases, scale, budget)
            } else {
                friction::identify(axis, &training, scale, budget)
            };
            let mut hold_rms = Rms::default();
            let mut hold_mean = 0.0;
            for (_, effort) in data.iter().filter(|(s, e)| s.holding && e.is_finite()) {
                hold_rms.observe(*effort);
                hold_mean = mean_step(hold_mean, *effort, hold_rms.count);
            }
            identified.hold_residual = (hold_rms.count > 0).then_some(friction::HoldResidual {
                samples: hold_rms.count,
                mean: hold_mean,
                rms: hold_rms.value,
            });
            identified
        })
        .collect()
}

#[derive(Default)]
struct LegCoverage {
    first: Option<f64>,
    last: Option<(u64, f64)>,
    contiguous_us: u64,
}

impl LegCoverage {
    fn observe(&mut self, at_us: u64, position: f64) {
        self.first.get_or_insert(position);
        if let Some((previous_at, _)) = self.last.replace((at_us, position)) {
            let delta = at_us - previous_at;
            if delta <= WINDOW_US {
                self.contiguous_us = self.contiguous_us.saturating_add(delta);
            }
        }
    }

    fn usable(&self) -> bool {
        self.contiguous_us >= WINDOW_US
            && self
                .first
                .zip(self.last)
                .is_some_and(|(first, (_, last))| (last - first).abs() >= ONSET_RAD)
    }
}

pub fn fitted_config(
    settings: &Settings,
    baseline: ServoTuning,
    fit: &friction::Identification,
) -> Option<ServoTuning> {
    if fit.positive.is_none() && fit.negative.is_none() {
        return None;
    }
    let budget = settings.max_friction.unwrap_or(fit.max_friction);
    if budget == 0.0 {
        return None;
    }
    let previous = baseline.joints[fit.axis];
    let inherited = if !baseline.friction_enabled {
        crate::tuning::StribeckTuning::default()
    } else if previous.stribeck.enabled {
        previous.stribeck
    } else {
        let curve = crate::tuning::FrictionCurve {
            coulomb: previous.coulomb,
            static_friction: previous.coulomb,
            viscous: previous.viscous,
            stribeck_velocity: previous.velocity_scale,
        };
        crate::tuning::StribeckTuning {
            enabled: true,
            positive: curve,
            negative: curve,
        }
    };
    let mut config = baseline;
    if !baseline.friction_enabled {
        for joint in &mut config.joints {
            joint.coulomb = 0.0;
            joint.viscous = 0.0;
            joint.stribeck.enabled = false;
        }
    }
    config.friction_enabled = true;
    let joint = &mut config.joints[fit.axis];
    joint.max_friction = budget;
    joint.stribeck.enabled = true;
    joint.stribeck.positive = fit
        .positive
        .as_ref()
        .map_or(inherited.positive, |d| d.curve);
    joint.stribeck.negative = fit
        .negative
        .as_ref()
        .map_or(inherited.negative, |d| d.curve);
    config.validate().ok()?;
    Some(config)
}

/// The baseline itself is scheduled by the caller. Each alternative changes
/// the selected axis's effective behavior independently of the other candidates.
pub fn auto_candidates(
    settings: &Settings,
    baseline: ServoTuning,
    axis: usize,
    fit: Option<&friction::Identification>,
    explore_motion: bool,
) -> Vec<(&'static str, ServoTuning)> {
    let Some(joint) = baseline.joints.get(axis) else {
        return Vec::new();
    };
    let has_friction = |config: &ServoTuning| {
        let joint = config.joints[axis];
        let active_curve = if joint.stribeck.enabled {
            [joint.stribeck.positive, joint.stribeck.negative]
                .iter()
                .any(|c| c.coulomb > 0.0 || c.static_friction > 0.0 || c.viscous > 0.0)
        } else {
            joint.coulomb > 0.0 || joint.viscous > 0.0
        };
        config.friction_enabled && joint.max_friction > 0.0 && active_curve
    };
    let mut candidates = Vec::new();
    if let Some(fit) = fit.filter(|f| f.axis == axis)
        && let Some(config) = fitted_config(settings, baseline, fit)
        && config != baseline
        && has_friction(&config)
    {
        candidates.push(("candidate_stribeck", config));
    }
    if has_friction(&baseline) {
        let mut config = baseline;
        config.joints[axis].max_friction = 0.0;
        candidates.push(("candidate_no_friction", config));
    }
    if explore_motion {
        // One 20% step keeps most of the baseline damping or velocity FF.
        // Zero FF separately tests whether sending velocity helps at all.
        let mut lower_kd = baseline;
        lower_kd.joints[axis].kd *= 0.8;
        if lower_kd != baseline {
            candidates.push(("candidate_lower_kd", lower_kd));
        }
        let mut lower_ff = baseline;
        lower_ff.joints[axis].velocity_ff *= 0.8;
        if lower_ff != baseline && lower_ff.joints[axis].velocity_ff > 0.0 {
            candidates.push(("candidate_lower_velocity_ff", lower_ff));
        }
        if joint.velocity_ff > 0.0 {
            let mut zero_ff = baseline;
            zero_ff.joints[axis].velocity_ff = 0.0;
            candidates.push(("candidate_zero_velocity_ff", zero_ff));
        }
    }
    candidates
}

#[derive(Clone, Debug)]
pub struct Leg {
    pub target: [f64; 7],
    pub speed: f64,
}

pub fn legs(settings: &Settings, axis: usize, center: [f64; 7]) -> Vec<Leg> {
    if validate_settings(settings).is_err()
        || axis >= 7
        || center.iter().any(|value| !value.is_finite())
    {
        return Vec::new();
    }
    let speeds = speeds(settings);
    let mut result = Vec::with_capacity(speeds.len() * 3);
    for speed in speeds {
        for offset in [settings.excursion / 2.0, -settings.excursion / 2.0, 0.0] {
            let mut target = center;
            if offset != 0.0 {
                target[axis] += offset;
            }
            result.push(Leg { target, speed });
        }
    }
    result
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Metrics {
    pub windows: u64,
    pub velocity_rms: f64,
    pub tracking_rms: f64,
    /// RMS change in position tracking error between adjacent fresh samples
    /// within completed measurement windows (rad).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tracking_repeatability: Option<f64>,
    pub tracking_peak: f64,
    pub other_peak: f64,
    pub valid_ms: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub smoothness: Option<Smoothness>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub motion: Option<MotionDiagnostics>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct MotionDiagnostics {
    pub source: String,
    pub samples: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start: Option<Lag>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reversal: Option<Lag>,
    /// Peak signed speed excess in contiguous, same-direction windows (rad/s).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pursuit_peak: Option<f64>,
    /// Peak absolute feedback torque during motion (Nm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub peak_effort: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hold: Option<Hold>,
}

#[derive(Clone, Default, Debug, Serialize, Deserialize)]
pub struct Lag {
    pub samples: u64,
    pub mean_ms: f64,
    pub max_ms: f64,
}

impl Lag {
    fn add(&mut self, delay_us: u64) {
        let delay_ms = delay_us as f64 / 1000.0;
        self.samples += 1;
        self.mean_ms = mean_step(self.mean_ms, delay_ms, self.samples);
        self.max_ms = self.max_ms.max(delay_ms);
    }
}

#[derive(Clone, Default, Debug, Serialize, Deserialize)]
pub struct Hold {
    pub samples: u64,
    /// Signed reference minus measured position (rad).
    pub position_bias: f64,
    pub effort_mean: f64,
}

fn mean_step(previous: f64, sample: f64, count: u64) -> f64 {
    let weight = 1.0 / count as f64;
    previous * (1.0 - weight) + sample * weight
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Smoothness {
    /// RMS of changes in signed velocity error between comparable adjacent windows (rad/s).
    pub ripple_rms: f64,
    /// Count of such pairs, not the count of individual velocity measurements.
    pub windows: u64,
    /// Signed speed groups allow repeated runs to be compared at the same speeds.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub bands: Vec<RippleBand>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct RippleBand {
    pub reference_velocity: f64,
    pub measured_velocity: f64,
    pub ripple_rms: f64,
    pub windows: u64,
}

const WINDOW_US: u64 = 100_000;
// Both streams must move this far from their own local position extremum.
// A common displacement threshold rejects encoder steps and constant offsets.
const ONSET_RAD: f64 = 0.0005;
const MAX_LAG_US: u64 = 1_000_000;

#[derive(Clone, Copy)]
struct DirectionEvent {
    at_us: u64,
    positive: bool,
}

#[derive(Default)]
struct DirectionSignal {
    extreme: Option<f64>,
    direction: Option<bool>,
}

impl DirectionSignal {
    fn anchor(&mut self, position: f64) {
        self.extreme = Some(position);
        self.direction = None;
    }

    fn observe(&mut self, at_us: u64, position: f64) -> Option<DirectionEvent> {
        let Some(extreme) = self.extreme else {
            self.extreme = Some(position);
            return None;
        };
        let delta = position - extreme;
        let positive = delta > 0.0;
        if self.direction == Some(positive) {
            self.extreme = Some(position);
            return None;
        }
        if delta.abs() < ONSET_RAD {
            return None;
        }
        self.extreme = Some(position);
        self.direction = Some(positive);
        Some(DirectionEvent { at_us, positive })
    }
}

#[derive(Default)]
struct MotionCollector {
    samples: u64,
    start: Lag,
    reversal: Lag,
    pursuit_peak: Option<f64>,
    peak_effort: Option<f64>,
    hold: Hold,
    last: Option<(u64, u64, f64)>,
    stopped_since: Option<(u64, f64, f64)>,
    initial_hold: bool,
    previous_direction: Option<bool>,
    sent: DirectionSignal,
    feedback: DirectionSignal,
    pending: Option<(DirectionEvent, bool)>,
    feedback_event: Option<DirectionEvent>,
}

impl MotionCollector {
    fn clear_continuity(&mut self) {
        self.last = None;
        self.stopped_since = None;
        self.initial_hold = false;
        self.previous_direction = None;
        self.sent = DirectionSignal::default();
        self.feedback = DirectionSignal::default();
        self.pending = None;
        self.feedback_event = None;
    }

    fn observe(
        &mut self,
        at_us: u64,
        sent_us: u64,
        reference: f64,
        measured: f64,
        effort: f64,
        moving: bool,
    ) {
        self.last = Some((at_us, sent_us, reference));
        self.samples += 1;
        if !moving {
            self.initial_hold = true;
            self.sent.anchor(reference);
            self.feedback.anchor(measured);
            self.pending = None;
            self.feedback_event = None;
            let (start, q, feedback) = *self
                .stopped_since
                .get_or_insert((at_us, reference, measured));
            if q != reference || (measured - feedback).abs() >= ONSET_RAD {
                self.stopped_since = Some((at_us, reference, measured));
            } else if at_us - start >= WINDOW_US && effort.is_finite() {
                self.hold.samples += 1;
                let n = self.hold.samples;
                self.hold.position_bias =
                    mean_step(self.hold.position_bias, reference - measured, n);
                self.hold.effort_mean = mean_step(self.hold.effort_mean, effort, n);
            }
            return;
        }
        self.stopped_since = None;
        if effort.is_finite() {
            self.peak_effort = Some(self.peak_effort.unwrap_or(0.0).max(effort.abs()));
        }
        if let Some(event) = self.sent.observe(sent_us, reference) {
            let reversal = self
                .previous_direction
                .is_some_and(|previous| previous != event.positive);
            let has_anchor = self.initial_hold || reversal;
            // Unanchored motion can establish a direction for a later reversal.
            self.pending = has_anchor.then_some((event, reversal));
            self.initial_hold = false;
            self.previous_direction = Some(event.positive);
        }
        if let Some(event) = self.feedback.observe(at_us, measured) {
            self.feedback_event = Some(event);
        }
        if let Some((sent, reversal)) = self.pending {
            if let Some(rx) = self
                .feedback_event
                .filter(|rx| rx.positive == sent.positive && rx.at_us >= sent.at_us)
            {
                self.pending = None;
                self.feedback_event = None;
                let delay_us = rx.at_us - sent.at_us;
                if delay_us <= MAX_LAG_US {
                    let lag = if reversal {
                        &mut self.reversal
                    } else {
                        &mut self.start
                    };
                    lag.add(delay_us);
                }
            } else if at_us - sent.at_us > MAX_LAG_US {
                self.pending = None;
            }
        }
    }

    fn finish(&self) -> Option<MotionDiagnostics> {
        (self.samples > 0).then(|| MotionDiagnostics {
            source: "serial_tx_complete_feedback_receipt".into(),
            samples: self.samples,
            start: (self.start.samples > 0).then(|| self.start.clone()),
            reversal: (self.reversal.samples > 0).then(|| self.reversal.clone()),
            pursuit_peak: self.pursuit_peak,
            peak_effort: self.peak_effort,
            hold: (self.hold.samples > 0).then(|| self.hold.clone()),
        })
    }
}

#[derive(Clone, Copy)]
struct WindowStart {
    at_us: u64,
    reference: f64,
    measured: f64,
}

#[derive(Default)]
struct Rms {
    count: u64,
    value: f64,
}

impl Rms {
    fn observe(&mut self, value: f64) {
        self.merge(value, 1);
    }

    fn merge(&mut self, rms: f64, windows: u64) {
        self.count = self.count.saturating_add(windows);
        let weight = windows as f64 / self.count as f64;
        // Avoid overflowing an intermediate sum of squares for finite inputs.
        self.value = (self.value * (1.0 - weight).sqrt()).hypot(rms * weight.sqrt());
    }
}

fn comparable_velocity(a: f64, b: f64) -> bool {
    a.signum() == b.signum() && a.abs().min(b.abs()) >= 0.8 * a.abs().max(b.abs())
}

fn speed_band(velocity: f64) -> (bool, i8) {
    // Quarter-octaves separate speed levels. The saturating i8 key bounds
    // storage to 512 signed groups per axis regardless of capture duration.
    (
        velocity.is_sign_negative(),
        (4.0 * velocity.abs().log2()).round() as i8,
    )
}

/// Constant-space measurements of the original, unscaled motion reference.
/// A window closes at the first valid moving frame at least 100 ms after its
/// start, using the actual elapsed time. No interpolation creates extra windows.
pub struct Collector {
    axis: usize,
    initial_measured: [f64; 7],
    last: Option<WindowStart>,
    window: Option<WindowStart>,
    window_direction: Option<bool>,
    ripple_window_valid: bool,
    previous_velocity: Option<(f64, f64)>,
    bands: BTreeMap<(bool, i8), RippleBand>,
    velocity: Rms,
    tracking: Rms,
    window_tracking_change: Rms,
    tracking_change: Rms,
    tracking_peak: f64,
    other_peak: f64,
    valid_us: u64,
    motion: MotionCollector,
}

impl Collector {
    pub fn new(axis: usize, initial_measured: [f64; 7]) -> Self {
        Self {
            axis,
            initial_measured,
            last: None,
            window: None,
            window_direction: None,
            ripple_window_valid: true,
            previous_velocity: None,
            bands: BTreeMap::new(),
            velocity: Rms::default(),
            tracking: Rms::default(),
            window_tracking_change: Rms::default(),
            tracking_change: Rms::default(),
            tracking_peak: 0.0,
            other_peak: 0.0,
            valid_us: 0,
            motion: MotionCollector::default(),
        }
    }

    /// Pair an actual completed TX with a fresh feedback receipt. Repeated TX
    /// targets are valid. Duplicate RX, retrograde TX and gaps break continuity.
    pub fn observe_sent(
        &mut self,
        at_us: u64,
        sent_us: u64,
        reference: [f64; 7],
        measured: [f64; 7],
        effort: f64,
        moving: bool,
    ) -> bool {
        if self.axis >= 7
            || sent_us > at_us
            || at_us - sent_us > WINDOW_US
            || reference
                .iter()
                .chain(&measured)
                .any(|value| !value.is_finite())
            || !(reference[self.axis] - measured[self.axis]).is_finite()
        {
            self.break_window();
            return false;
        }
        let reference_q = reference[self.axis];
        if let Some((last_rx, last_tx, last_q)) = self.motion.last {
            if at_us <= last_rx
                || sent_us < last_tx
                || (sent_us == last_tx && reference_q != last_q)
            {
                self.break_window();
                return false;
            }
            if at_us - last_rx > WINDOW_US {
                self.break_window();
            }
        }
        if moving {
            self.observe(at_us, reference, measured, true);
        } else {
            self.break_velocity_window();
        }
        self.motion.observe(
            at_us,
            sent_us,
            reference_q,
            measured[self.axis],
            effort,
            moving,
        );
        true
    }

    /// A normal handoff starts a new velocity window at the last observed
    /// position extrema, so an opposite start still counts as a reversal.
    pub fn finish_leg(&mut self) {
        let direction = self.motion.previous_direction;
        let sent = self.motion.sent.extreme;
        let feedback = self.motion.feedback.extreme;
        let last = self.motion.last;
        self.break_window();
        if let (Some(sent), Some(feedback)) = (sent, feedback) {
            self.motion.sent.anchor(sent);
            self.motion.feedback.anchor(feedback);
            self.motion.previous_direction = direction;
            self.motion.last = last;
        }
    }

    pub fn settled_hold(&self) -> bool {
        self.motion
            .last
            .zip(self.motion.stopped_since)
            .is_some_and(|((at, _, _), (start, _, _))| at - start >= WINDOW_US)
    }

    /// Stops and invalid numbers discard the partial window. A finite moving
    /// frame after a clock discontinuity may start a new window, but contributes
    /// no velocity or valid duration across the discontinuity. Sparse moving
    /// frames use their actual elapsed time without an arbitrary gap cutoff.
    pub fn observe(&mut self, at_us: u64, reference: [f64; 7], measured: [f64; 7], moving: bool) {
        if !moving
            || self.axis >= 7
            || self
                .initial_measured
                .iter()
                .chain(reference.iter())
                .chain(measured.iter())
                .any(|value| !value.is_finite())
        {
            self.break_window();
            return;
        }
        let tracking_error = reference[self.axis] - measured[self.axis];
        let mut other_peak: f64 = 0.0;
        for (axis, position) in measured.iter().enumerate() {
            if axis != self.axis {
                let drift = (position - self.initial_measured[axis]).abs();
                if !drift.is_finite() {
                    self.break_window();
                    return;
                }
                other_peak = other_peak.max(drift);
            }
        }
        if !tracking_error.is_finite() {
            self.break_window();
            return;
        }
        let current = WindowStart {
            at_us,
            reference: reference[self.axis],
            measured: measured[self.axis],
        };
        if let Some(last) = self.last {
            if at_us <= last.at_us {
                self.break_window();
            } else {
                let step = current.reference - last.reference;
                // Several fresh RX frames may share one TX target. Only a
                // nonzero step supplies direction; an entire idle window
                // clears the previous velocity when its net displacement is zero.
                let reversal = step != 0.0
                    && self
                        .window_direction
                        .replace(step > 0.0)
                        .is_some_and(|d| d != (step > 0.0));
                if at_us - last.at_us > WINDOW_US || reversal {
                    self.ripple_window_valid = false;
                    self.previous_velocity = None;
                } else {
                    let previous_error = last.reference - last.measured;
                    self.window_tracking_change
                        .observe(tracking_error - previous_error);
                }
            }
        }
        self.last = Some(current);
        if let Some(start) = self.window {
            let elapsed_us = at_us - start.at_us;
            if elapsed_us >= WINDOW_US {
                let reference_delta = current.reference - start.reference;
                let measured_delta = current.measured - start.measured;
                let dt = elapsed_us as f64 / 1_000_000.0;
                let error = (measured_delta - reference_delta) / dt;
                if !error.is_finite() {
                    self.break_window();
                    return;
                }
                let changes = std::mem::take(&mut self.window_tracking_change);
                if changes.count > 0 {
                    self.tracking_change.merge(changes.value, changes.count);
                }
                self.velocity.observe(error);
                if self.ripple_window_valid {
                    let start_error = start.reference - start.measured;
                    let direction = if reference_delta != 0.0 {
                        reference_delta.signum()
                    } else {
                        start_error.signum()
                    };
                    if self.motion.last.is_some()
                        && measured_delta.signum() == direction
                        && (reference_delta != 0.0 || tracking_error.abs() < start_error.abs())
                    {
                        let excess = (error * direction).max(0.0);
                        self.motion.pursuit_peak =
                            Some(self.motion.pursuit_peak.unwrap_or(0.0).max(excess));
                    }
                    self.observe_ripple(reference_delta / dt, measured_delta / dt);
                }
                self.window_direction = None;
                self.ripple_window_valid = true;
                self.valid_us = self.valid_us.saturating_add(elapsed_us);
                self.window = Some(current);
            }
        } else {
            self.window = Some(current);
        }
        self.tracking.observe(tracking_error);
        self.tracking_peak = self.tracking_peak.max(tracking_error.abs());
        self.other_peak = self.other_peak.max(other_peak);
    }

    fn observe_ripple(&mut self, reference: f64, measured: f64) {
        if reference == 0.0 || !reference.is_finite() || !measured.is_finite() {
            self.previous_velocity = None;
            return;
        }
        let Some((prev_reference, prev_measured)) =
            self.previous_velocity.replace((reference, measured))
        else {
            return;
        };
        let ripple = (measured - reference) - (prev_measured - prev_reference);
        if !comparable_velocity(prev_reference, reference) || !ripple.is_finite() {
            return;
        }
        let reference = 0.5 * prev_reference + 0.5 * reference;
        let measured = 0.5 * prev_measured + 0.5 * measured;
        let band = self.bands.entry(speed_band(reference)).or_default();
        band.windows += 1;
        let w = 1.0 / band.windows as f64;
        band.reference_velocity = (1.0 - w) * band.reference_velocity + w * reference;
        band.measured_velocity = (1.0 - w) * band.measured_velocity + w * measured;
        band.ripple_rms = (band.ripple_rms * (1.0 - w).sqrt()).hypot(ripple * w.sqrt());
    }

    pub fn finish(&self) -> Option<Metrics> {
        let mut ripple = Rms::default();
        for band in self.bands.values() {
            ripple.merge(band.ripple_rms, band.windows);
        }
        let metrics = Metrics {
            windows: self.velocity.count,
            velocity_rms: self.velocity.value,
            tracking_rms: self.tracking.value,
            tracking_repeatability: (self.tracking_change.count > 0)
                .then_some(self.tracking_change.value),
            tracking_peak: self.tracking_peak,
            other_peak: self.other_peak,
            valid_ms: self.valid_us / 1000,
            smoothness: (ripple.count > 0).then(|| Smoothness {
                windows: ripple.count,
                ripple_rms: ripple.value,
                bands: self.bands.values().cloned().collect(),
            }),
            motion: self.motion.finish(),
        };
        let observed_diagnostics = metrics.motion.as_ref().is_some_and(|motion| {
            motion.hold.is_some()
                || motion.start.is_some()
                || motion.reversal.is_some()
                || motion.peak_effort.is_some()
        });
        (metrics_valid(&metrics) || observed_diagnostics).then_some(metrics)
    }

    pub fn break_window(&mut self) {
        self.break_velocity_window();
        self.motion.clear_continuity();
    }

    fn break_velocity_window(&mut self) {
        self.window = None;
        self.window_tracking_change = Rms::default();
        self.last = None;
        self.previous_velocity = None;
        self.window_direction = None;
        self.ripple_window_valid = true;
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Trial {
    pub index: usize,
    pub phase: String,
    #[serde(default)]
    pub axis: Option<usize>,
    pub config: ServoTuning,
    pub metrics: Option<Metrics>,
    #[serde(default = "joint_space")]
    pub space: String,
    #[serde(default)]
    pub metrics_by_joint: Option<Vec<Option<Metrics>>>,
}

fn joint_space() -> String {
    "joint".into()
}

fn metrics_valid(metrics: &Metrics) -> bool {
    metrics.windows > 0
        && metrics.valid_ms > 0
        && [
            metrics.velocity_rms,
            metrics.tracking_rms,
            metrics.tracking_peak,
            metrics.other_peak,
        ]
        .iter()
        .all(|value| value.is_finite() && *value >= 0.0)
}

fn valid_metrics(trial: &Trial) -> Option<&Metrics> {
    trial
        .metrics
        .as_ref()
        .filter(|metrics| metrics_valid(metrics))
}

fn normalized_error(baseline: f64, candidate: f64) -> f64 {
    if baseline > 0.0 {
        candidate / baseline
    } else if candidate == 0.0 {
        1.0
    } else {
        f64::INFINITY
    }
}

/// Lower is better; the baseline scores 1.0. Each RMS is normalized in its
/// own units, with 60% velocity and 40% position tracking. An unchanged exact
/// zero scores 1.0 for that component; a regression from zero scores infinity.
/// Missing/invalid measurements score infinity, with no minimum duration or
/// improvement beyond the existence of a measured position window.
pub fn score(baseline: &Metrics, candidate: &Metrics) -> f64 {
    if !metrics_valid(baseline) || !metrics_valid(candidate) {
        return f64::INFINITY;
    }
    0.6 * normalized_error(baseline.velocity_rms, candidate.velocity_rms)
        + 0.4 * normalized_error(baseline.tracking_rms, candidate.tracking_rms)
}

pub fn recommend(baseline: &Trial, candidates: &[Trial]) -> Option<usize> {
    let baseline = valid_metrics(baseline)?;
    let mut best: Option<(usize, f64)> = None;
    for candidate in candidates {
        let Some(metrics) = valid_metrics(candidate) else {
            continue;
        };
        let error = score(baseline, metrics);
        if error < 1.0 && best.is_none_or(|(_, best_error)| error < best_error) {
            best = Some((candidate.index, error));
        }
    }
    best.map(|(index, _)| index)
}

// Ignore floating-point subtraction noise near zero, in SI units.
const ROUND_OFF: f64 = 1e-12;

fn moving_band(band: &RippleBand) -> bool {
    band.reference_velocity.abs() > ROUND_OFF
        && band.measured_velocity * band.reference_velocity.signum() > ROUND_OFF
}

/// A Cartesian pass can supply motion evidence in a single direction.
/// An unmoving encoder can have zero ripple in response to a ramp.
pub fn auto_ripple(metrics: &Metrics) -> Option<f64> {
    let s = metrics.smoothness.as_ref()?;
    if !metrics_valid(metrics) || s.windows == 0 || !s.ripple_rms.is_finite() || s.ripple_rms < 0.0
    {
        return None;
    }
    let mut count = 0_u64;
    for b in &s.bands {
        if b.windows == 0
            || !b.reference_velocity.is_finite()
            || !b.measured_velocity.is_finite()
            || !b.ripple_rms.is_finite()
            || b.ripple_rms < 0.0
        {
            return None;
        }
        count = count.checked_add(b.windows)?;
    }
    (count == s.windows && s.bands.iter().any(moving_band)).then_some(s.ripple_rms)
}

/// Pool only shared signed speeds, with identical weights across all runs.
/// Report which directions actually contributed shared moving windows. A
/// Cartesian pass can move a joint in just one direction; a joint round trip
/// needs independently observed motion in both.
fn matched_ripples<const N: usize>(runs: [&Metrics; N]) -> Option<([f64; N], [bool; 2])> {
    for run in runs {
        auto_ripple(run)?;
    }
    let baseline = &runs[0].smoothness.as_ref()?.bands;
    let mut rms: [Rms; N] = std::array::from_fn(|_| Rms::default());
    let mut matched_direction = [false; 2];
    // Bands are stored in signed speed-group order. Match the closest unused
    // speed, including across a group boundary if two repeats straddle it.
    let mut cursor = [0; N];
    'bands: for base in baseline.iter().filter(|b| moving_band(b)) {
        let mut matched = [base; N];
        let mut next = cursor;
        for (i, run) in runs.iter().enumerate().skip(1) {
            let Some((offset, band)) = run.smoothness.as_ref()?.bands[cursor[i]..]
                .iter()
                .enumerate()
                .filter(|(_, b)| {
                    moving_band(b)
                        && comparable_velocity(base.reference_velocity, b.reference_velocity)
                })
                .min_by(|(_, a), (_, b)| {
                    let distance = |band: &RippleBand| {
                        (band.reference_velocity - base.reference_velocity).abs()
                    };
                    distance(a).total_cmp(&distance(b))
                })
            else {
                continue 'bands;
            };
            matched[i] = band;
            next[i] += offset + 1;
        }
        cursor = next;
        let count = matched.iter().map(|b| b.windows).min()?;
        for (total, band) in rms.iter_mut().zip(matched) {
            total.merge(band.ripple_rms, count);
        }
        matched_direction[usize::from(base.reference_velocity.is_sign_negative())] = true;
    }
    matched_direction
        .contains(&true)
        .then(|| (rms.map(|r| r.value), matched_direction))
}

pub fn auto_ripple_pair(baseline: &Metrics, candidate: &Metrics) -> Option<(f64, f64)> {
    let ([before, after], _) = matched_ripples([baseline, candidate])?;
    Some((before, after))
}

fn joint_ripples<const N: usize>(runs: [&Metrics; N]) -> Option<[f64; N]> {
    let (ripple, directions) = matched_ripples(runs)?;
    (directions == [true, true]).then_some(ripple)
}

/// Rank a joint only when both directions have actual measured motion.
pub fn auto_joint_ripple(metrics: &Metrics) -> Option<f64> {
    let [ripple] = joint_ripples([metrics])?;
    Some(ripple)
}

/// Screen a joint round trip using shared forward and reverse motion and the
/// position sampling variation observed in the baseline trial.
pub fn auto_improvement(baseline: &Metrics, candidate: &Metrics) -> Option<f64> {
    let [before, after] = joint_ripples([baseline, candidate])?;
    let tolerance = baseline.tracking_repeatability.unwrap_or(0.0);
    (before - after > ROUND_OFF && auto_tracking_ok(baseline, candidate, tolerance))
        .then(|| 1.0 - after / before)
}

pub fn auto_tracking_ok(baseline: &Metrics, candidate: &Metrics, repeat_difference: f64) -> bool {
    [
        baseline.tracking_rms,
        candidate.tracking_rms,
        repeat_difference,
    ]
    .iter()
    .all(|x| x.is_finite() && *x >= 0.0)
        && candidate.tracking_rms <= baseline.tracking_rms + repeat_difference + ROUND_OFF
}

/// Prefer a ripple reduction that also improves both tracking measures. Among
/// otherwise comparable candidates prefer preserved velocity tracking, then
/// greater ripple reduction. Exact ties retain the earlier trial.
pub fn auto_recommend(baseline: &Trial, candidates: &[Trial]) -> Option<usize> {
    let axis = baseline.axis?;
    let base = valid_metrics(baseline)?;
    let mut best = None;
    for trial in candidates
        .iter()
        .filter(|t| t.axis == Some(axis) && t.space == baseline.space)
    {
        let Some(metrics) = valid_metrics(trial) else {
            continue;
        };
        let Some(gain) = auto_improvement(base, metrics) else {
            continue;
        };
        let rank = (
            base.velocity_rms - metrics.velocity_rms > ROUND_OFF
                && base.tracking_rms - metrics.tracking_rms > ROUND_OFF,
            metrics.velocity_rms <= base.velocity_rms + ROUND_OFF,
            gain,
        );
        if best.is_none_or(|(_, best_rank)| rank > best_rank) {
            best = Some((trial.index, rank));
        }
    }
    best.map(|(index, _)| index)
}

/// Independent confirmation uses the observed baseline-to-baseline variation
/// as the ripple noise allowance. For tracking, use the larger of the
/// between-baseline difference and the initial baseline's sampling variation.
pub fn auto_confirm(initial: &Metrics, repeat: &Metrics, candidate: &Metrics) -> Option<f64> {
    let [first, second, after] = joint_ripples([initial, repeat, candidate])?;
    let best_baseline = first.min(second);
    let repeat_difference = (first - second).abs();
    let tracking_difference = (initial.tracking_rms - repeat.tracking_rms)
        .abs()
        .max(initial.tracking_repeatability.unwrap_or(0.0));
    let worse_tracking = if initial.tracking_rms >= repeat.tracking_rms {
        initial
    } else {
        repeat
    };
    (best_baseline - after > repeat_difference + ROUND_OFF
        && reproduced_baseline_speeds(initial, repeat, candidate)
        && auto_tracking_ok(worse_tracking, candidate, tracking_difference)
        && within_repeat_peak(
            initial.tracking_peak,
            repeat.tracking_peak,
            candidate.tracking_peak,
        )
        && auto_effort_ok(initial, repeat, candidate))
    .then(|| 1.0 - after / best_baseline)
}

fn reproduced_baseline_speeds(initial: &Metrics, repeat: &Metrics, candidate: &Metrics) -> bool {
    let (Some(first), Some(second), Some(after)) = (
        &initial.smoothness,
        &repeat.smoothness,
        &candidate.smoothness,
    ) else {
        return false;
    };
    let includes = |smoothness: &Smoothness, reference: f64| {
        smoothness.bands.iter().any(|band| {
            band.windows >= 2
                && moving_band(band)
                && comparable_velocity(reference, band.reference_velocity)
        })
    };
    first
        .bands
        .iter()
        .filter(|band| band.windows >= 2 && moving_band(band))
        .all(|band| {
            !includes(second, band.reference_velocity) || includes(after, band.reference_velocity)
        })
}

fn within_repeat_peak(initial: f64, repeat: f64, candidate: f64) -> bool {
    [initial, repeat, candidate]
        .iter()
        .all(|x| x.is_finite() && *x >= 0.0)
        && candidate <= initial.max(repeat) + (initial - repeat).abs() + ROUND_OFF
}

pub fn auto_effort_ok(initial: &Metrics, repeat: &Metrics, candidate: &Metrics) -> bool {
    let peak = |metrics: &Metrics| metrics.motion.as_ref().and_then(|m| m.peak_effort);
    match (peak(initial), peak(repeat), peak(candidate)) {
        (Some(initial), Some(repeat), Some(candidate)) => {
            within_repeat_peak(initial, repeat, candidate)
        }
        (None, None, None) => {
            initial.motion.is_none() && repeat.motion.is_none() && candidate.motion.is_none()
        }
        _ => false,
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Point {
    pub t_ms: u32,
    pub trial: usize,
    pub axis: usize,
    pub reference: [f64; 7],
    pub command: Option<[f64; 7]>,
    pub feedback: [f64; 7],
    pub velocity: [f64; 7],
    pub feedback_velocity: [f64; 7],
    pub feedback_age_ms: [u16; 7],
    pub command_at_ms: Option<u32>,
    #[serde(default)]
    pub effort: Option<[f64; 7]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feedforward_effort: Option<[f64; 7]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub driver_temperature: Option<[f64; 7]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub winding_temperature: Option<[f64; 7]>,
    #[serde(default = "joint_space")]
    pub space: String,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Choice {
    pub axis: usize,
    pub baseline_index: usize,
    pub candidate_index: usize,
    pub after_index: Option<usize>,
    pub velocity_change: f64,
    pub tracking_change: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MotorFault {
    pub axis: usize,
    pub code: u32,
    pub message: String,
    /// Receipt time of the fault frame relative to calibration start.
    pub t_ms: u32,
    pub driver_temperature: f64,
    pub winding_temperature: f64,
    pub position: f64,
    pub command: Option<f64>,
    pub feedforward_effort: Option<f64>,
    pub effort: f64,
    pub voltage: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Report {
    pub id: String,
    pub request_id: String,
    pub created_at_ms: i64,
    pub side: String,
    pub port: String,
    pub settings: Settings,
    pub center_reference: [f64; 7],
    pub center_measured: [f64; 7],
    pub tcp: Option<crate::kinematics::Pose>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_payload: Option<ToolPayload>,
    pub baseline: ServoTuning,
    pub recommended: Option<ServoTuning>,
    pub trials: Vec<Trial>,
    pub outcome: String,
    pub improvement: Option<f64>,
    pub message: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fault: Option<MotorFault>,
    #[serde(default)]
    pub choices: Vec<Choice>,
    #[serde(default)]
    pub sample_count: usize,
    #[serde(default)]
    pub captured_samples: usize,
    #[serde(default)]
    pub curves: Arc<Vec<Point>>,
    #[serde(default)]
    pub identification: Vec<friction::Identification>,
}

impl Report {
    /// Metadata for live snapshots/history; the recorded sample count survives.
    pub fn summary(&self) -> Self {
        Self {
            curves: Arc::default(),
            ..self.clone()
        }
    }

    /// Select real samples without interpolation. Keep each segment's endpoints
    /// and per-bucket extrema of tracking errors, measured torque and temperatures.
    /// A zero budget returns all retained samples. Already sorted records share
    /// their allocation; reservoir records are sorted only on a worker thread.
    pub fn for_plot(&self, max_points: usize) -> Self {
        if !self
            .curves
            .windows(2)
            .all(|pair| pair[0].t_ms <= pair[1].t_ms)
        {
            let mut sorted = self.clone();
            Arc::make_mut(&mut sorted.curves).sort_unstable_by_key(|point| point.t_ms);
            return sorted.for_plot(max_points);
        }
        if max_points == 0 || self.curves.len() <= max_points {
            return self.clone();
        }
        // The fault view opens on the preceding five seconds. Prefer its real
        // retained points when the requested plot budget can accommodate them.
        let before_fault = self.fault.as_ref().map_or(self.curves.len(), |fault| {
            self.curves
                .partition_point(|p| p.t_ms < fault.t_ms.saturating_sub(5_000))
        });
        let trial_segments =
            |until| self.curves[..until].chunk_by(|a, b| a.trial == b.trial && a.axis == b.axis);
        let endpoint_count = |until| {
            trial_segments(until)
                .map(|part| part.len().min(2))
                .sum::<usize>()
        };
        let tail_len = self.curves.len() - before_fault;
        let tail_start = if tail_len + endpoint_count(before_fault) <= max_points {
            before_fault
        } else {
            self.curves.len()
        };
        let endpoints = endpoint_count(tail_start);
        let reserved = self.curves.len() - tail_start;
        let mut interiors_left = tail_start - endpoints;
        let mut extras_left = max_points
            .saturating_sub(endpoints + reserved)
            .min(interiors_left);
        let mut curves = Vec::with_capacity(endpoints + extras_left + reserved);
        for segment in trial_segments(tail_start) {
            let interior = segment.len().saturating_sub(2);
            let extra = if interiors_left == 0 {
                0
            } else {
                (extras_left as u128 * interior as u128 / interiors_left as u128) as usize
            };
            interiors_left -= interior;
            extras_left -= extra;
            curves.push(segment[0].clone());
            for index in plot_indices(segment, extra) {
                curves.push(segment[index].clone());
            }
            if segment.len() > 1 {
                curves.push(segment[segment.len() - 1].clone());
            }
        }
        curves.extend_from_slice(&self.curves[tail_start..]);
        Self {
            curves: Arc::new(curves),
            ..self.clone()
        }
    }
}

fn plot_indices(points: &[Point], extra: usize) -> Vec<usize> {
    let mut selected = BTreeSet::new();
    let interior = points.len().saturating_sub(2);
    // Each bucket can contribute two extrema per signal per joint.
    let available = [
        true,
        true,
        points.iter().any(|p| p.effort.is_some()),
        points.iter().any(|p| p.feedforward_effort.is_some()),
        points.iter().any(|p| p.driver_temperature.is_some()),
        points.iter().any(|p| p.winding_temperature.is_some()),
    ];
    let signals: Vec<_> = (0..available.len())
        .filter(|&i| available[i])
        .take((extra / (7 * 2)).max(2))
        .collect();
    let buckets = extra / (7 * 2 * signals.len());
    for bucket in 0..buckets {
        let from = 1 + bucket * interior / buckets;
        let to = 1 + (bucket + 1) * interior / buckets;
        for axis in 0..7 {
            let mut extrema = [None::<(usize, f64, usize, f64)>; 6];
            for (i, p) in points[from..to].iter().enumerate() {
                let index = from + i;
                let values = [
                    Some(p.feedback[axis] - p.command.as_ref().unwrap_or(&p.reference)[axis]),
                    Some(p.feedback_velocity[axis] - p.velocity[axis]),
                    p.effort.as_ref().map(|v| v[axis]),
                    p.feedforward_effort.as_ref().map(|v| v[axis]),
                    p.driver_temperature.as_ref().map(|v| v[axis]),
                    p.winding_temperature.as_ref().map(|v| v[axis]),
                ];
                for &signal in &signals {
                    if let Some(value) = values[signal] {
                        let (min_i, min, max_i, max) =
                            extrema[signal].get_or_insert((index, value, index, value));
                        if value < *min {
                            (*min_i, *min) = (index, value);
                        }
                        if value > *max {
                            (*max_i, *max) = (index, value);
                        }
                    }
                }
            }
            for (min, _, max, _) in extrema.into_iter().flatten() {
                selected.extend([min, max]);
            }
        }
    }
    for slot in 1..=extra {
        if selected.len() == extra {
            break;
        }
        let offset = (slot as u128 * (points.len() - 1) as u128 / (extra + 1) as u128) as usize;
        selected.insert(offset);
    }
    selected.into_iter().collect()
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Status {
    pub id: String,
    pub request_id: String,
    pub state: String,
    pub stage: String,
    pub axis: usize,
    pub trial_index: usize,
    pub trial_count: usize,
    pub leg_index: usize,
    pub leg_count: usize,
    pub progress: f64,
    pub report: Option<Report>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub live: Option<Point>,
    #[serde(default = "joint_space")]
    pub space: String,
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::{Value, json};

    fn close(actual: f64, expected: f64) {
        assert!(
            actual.is_finite() && (actual - expected).abs() < 1e-10,
            "expected {expected}, got {actual}"
        );
    }

    #[test]
    fn automatic_and_explicit_speed_programs_revisit_the_same_previewed_range() {
        let defaults: Settings = serde_json::from_str("{}").unwrap();
        assert_eq!(defaults.axis, None);
        assert_eq!(defaults.max_friction, None);
        assert_eq!(
            speeds(&defaults),
            vec![defaults.speed / 2.0, defaults.speed, defaults.speed * 2.0]
        );
        let center = [0.5, -0.4, 0.3, -0.2, 0.1, -0.0, 0.7];
        for speed_levels in [Vec::new(), vec![0.00001, 0.03, 0.8, 1.2]] {
            let settings = Settings {
                speeds: speed_levels,
                ..defaults.clone()
            };
            let levels = speeds(&settings);
            for axis in 0..7 {
                let programme = legs(&settings, axis, center);
                assert_eq!(programme.len(), levels.len() * 3);
                for (index, leg) in programme.iter().enumerate() {
                    let offset =
                        [settings.excursion / 2.0, -settings.excursion / 2.0, 0.0][index % 3];
                    close(leg.target[axis], center[axis] + offset);
                    close(leg.speed, levels[index / 3]);
                    for other in (0..7).filter(|other| *other != axis) {
                        assert_eq!(leg.target[other].to_bits(), center[other].to_bits());
                    }
                    if index % 3 == 2 {
                        assert_eq!(leg.target.map(f64::to_bits), center.map(f64::to_bits));
                    }
                }
            }
        }
    }

    #[test]
    fn settings_use_finite_positive_test_speeds_and_legacy_optional_budgets() {
        let baseline = ServoTuning::default();
        let legacy: Settings = serde_json::from_str(r#"{"axis":3,"max_friction":12.5}"#).unwrap();
        assert_eq!(legacy.max_friction, Some(12.5));
        assert!(validate(&legacy, &baseline).is_ok());
        assert!(
            validate(
                &Settings {
                    max_friction: Some(0.0),
                    ..legacy.clone()
                },
                &baseline
            )
            .is_ok()
        );
        for bad in [f64::NAN, f64::INFINITY, -1.0, 0.0] {
            let settings = Settings {
                speeds: vec![bad],
                ..legacy.clone()
            };
            assert!(validate(&settings, &baseline).is_err());
            assert!(legs(&settings, 3, [0.0; 7]).is_empty());
        }
        assert!(
            validate(
                &Settings {
                    speed: f64::MAX,
                    ..legacy.clone()
                },
                &baseline
            )
            .is_err()
        );
        assert!(
            validate(
                &Settings {
                    speed: f64::MAX,
                    speeds: vec![0.1],
                    ..legacy.clone()
                },
                &baseline
            )
            .is_ok()
        );
        assert!(
            validate(
                &Settings {
                    axis: Some(7),
                    ..legacy.clone()
                },
                &baseline
            )
            .is_err()
        );
        assert!(legs(&legacy, 7, [0.0; 7]).is_empty());
    }

    fn identified(axis: usize) -> friction::Identification {
        serde_json::from_value(json!({
            "axis":axis,"source":"feedback_effort_residual","samples":1000,
            "max_friction":1.25,"inertia":0.02,
            "positive":{"curve":{"coulomb":0.2,"static_friction":0.4,"viscous":0.3,"stribeck_velocity":0.025},
                "samples":500,"velocity_min":0.002,"velocity_max":0.1,"rmse":0.003,"points":[]},
            "negative":{"curve":{"coulomb":0.3,"static_friction":0.5,"viscous":0.4,"stribeck_velocity":0.04},
                "samples":500,"velocity_min":0.002,"velocity_max":0.1,"rmse":0.004,"points":[]}
        })).unwrap()
    }

    #[test]
    fn auto_candidates_change_one_axis_and_one_motion_parameter_per_trial() {
        let mut baseline = ServoTuning {
            friction_enabled: true,
            ..Default::default()
        };
        for joint in &mut baseline.joints {
            joint.coulomb = 0.25;
            joint.viscous = 0.1;
        }
        let axis = 4;
        let fit = identified(axis);
        let candidates = auto_candidates(&Settings::default(), baseline, axis, Some(&fit), true);
        assert_eq!(candidates.len(), 5);
        for (phase, config) in candidates {
            assert!(config.friction_enabled);
            config.validate().unwrap();
            let mut expected = baseline;
            match phase {
                "candidate_stribeck" => {
                    expected = fitted_config(&Settings::default(), baseline, &fit).unwrap();
                }
                "candidate_no_friction" => {
                    expected.joints[axis].max_friction = 0.0;
                    for speed in [-0.1, 0.1] {
                        let mut effort = baseline
                            .apply([speed; 7], [0.0; 7])
                            .unwrap()
                            .friction_applied;
                        assert_ne!(effort[axis], 0.0);
                        effort[axis] = 0.0;
                        assert_eq!(
                            config.apply([speed; 7], [0.0; 7]).unwrap().friction_applied,
                            effort
                        );
                    }
                }
                "candidate_lower_kd" => expected.joints[axis].kd *= 0.8,
                "candidate_lower_velocity_ff" => expected.joints[axis].velocity_ff *= 0.8,
                "candidate_zero_velocity_ff" => expected.joints[axis].velocity_ff = 0.0,
                _ => panic!("unexpected candidate {phase}"),
            }
            assert_eq!(config, expected);
        }
        let other = auto_candidates(&Settings::default(), baseline, 1, Some(&fit), false);
        assert_eq!(other.len(), 1);
        assert_eq!(other[0].0, "candidate_no_friction");
        baseline.friction_enabled = false;
        baseline.joints[axis].kd = 0.0;
        baseline.joints[axis].velocity_ff = 0.0;
        assert!(auto_candidates(&Settings::default(), baseline, axis, None, true).is_empty());
    }

    #[test]
    fn fitted_compensation_is_directional_preserves_gains_and_keeps_dormant_axes_off() {
        let mut baseline = ServoTuning::default();
        for (axis, joint) in baseline.joints.iter_mut().enumerate() {
            joint.coulomb = 0.2;
            joint.viscous = 0.3;
            joint.stribeck.enabled = true;
            joint.kd += axis as f64;
            joint.velocity_ff = 0.8;
        }
        let fit = identified(3);
        let candidate = fitted_config(&Settings::default(), baseline, &fit).unwrap();
        assert!(candidate.friction_enabled && candidate.joints[3].stribeck.enabled);
        assert_eq!(candidate.joints[3].max_friction, fit.max_friction);
        assert_eq!(
            candidate.joints[3].stribeck.positive,
            fit.positive.as_ref().unwrap().curve
        );
        assert_eq!(
            candidate.joints[3].stribeck.negative,
            fit.negative.as_ref().unwrap().curve
        );
        let output = candidate.apply([0.02; 7], [0.0; 7]).unwrap();
        for axis in 0..7 {
            assert_eq!(candidate.joints[axis].kd, baseline.joints[axis].kd);
            assert_eq!(
                candidate.joints[axis].velocity_ff,
                baseline.joints[axis].velocity_ff
            );
            if axis != 3 {
                assert_eq!(output.friction_requested[axis], 0.0);
            }
        }
        let explicit = fitted_config(
            &Settings {
                max_friction: Some(3.0),
                ..Settings::default()
            },
            baseline,
            &fit,
        )
        .unwrap();
        assert_eq!(explicit.joints[3].max_friction, 3.0);
        assert!(
            fitted_config(
                &Settings {
                    max_friction: Some(0.0),
                    ..Settings::default()
                },
                baseline,
                &fit
            )
            .is_none()
        );
        let mut partial = fit;
        partial.negative = None;
        let partial_config = fitted_config(&Settings::default(), baseline, &partial).unwrap();
        assert_eq!(
            partial_config.joints[3].stribeck.negative,
            crate::tuning::FrictionCurve::default()
        );
        assert_eq!(
            partial_config.joints[3].stribeck.positive,
            partial.positive.as_ref().unwrap().curve
        );
        partial.positive = None;
        assert!(fitted_config(&Settings::default(), baseline, &partial).is_none());
    }

    #[test]
    fn feedback_effort_identification_subtracts_actual_pose_gravity_without_using_ff_commands() {
        let model = Kinematics::load("right").unwrap();
        let axis = 1;
        let mut recording = ObservationRecording::new(1600, 1);
        for i in 0..1600 {
            let t = i as f64 * 0.02;
            let mut q = [0.3, 0.7, 1.1, 0.9, -0.4, 0.2, -0.3];
            q[axis] += 0.1 * (t * 0.8).sin();
            let velocity = 0.08 * (t * 0.8).cos();
            let acceleration = -0.064 * (t * 0.8).sin();
            recording.push(
                (axis, 0),
                Observation::new(
                    axis,
                    i * 20_000,
                    q,
                    velocity,
                    model.gravity(&q).unwrap()[axis]
                        + 0.12 * (velocity / 0.02).tanh()
                        + 0.2 * velocity
                        + 0.03 * acceleration,
                ),
            );
        }
        let result = identify(
            &recording.into_samples(),
            &model,
            &Settings {
                axis: Some(axis),
                ..Settings::default()
            },
            &ServoTuning::default(),
        );
        assert_eq!(result.len(), 1);
        assert_eq!(result[0].source, "feedback_effort_residual");
        assert!(result[0].positive.is_some() && result[0].negative.is_some());
        assert!(
            result[0].max_friction < 0.2,
            "model gravity leaked into the friction budget"
        );
        for direction in [&result[0].positive, &result[0].negative] {
            assert!(direction.as_ref().unwrap().rmse < 0.02);
        }
    }

    #[test]
    fn payload_gravity_is_removed_from_settled_hold_residuals() {
        let model = Kinematics::load("right").unwrap();
        let axis = 1;
        let payload = ToolPayload {
            mass_kg: 0.9,
            center_of_mass_m: [0.13, 0.0, 0.04],
        };
        let mut recording = ObservationRecording::new(16, 3);
        for (i, shoulder) in [0.35, 0.7, 0.9].into_iter().enumerate() {
            let q = [0.3, shoulder, 1.1, 0.9, -0.4, 0.2, -0.3];
            let effort = model.gravity_with_payload(&q, payload).unwrap()[axis] - 0.12;
            recording.push(
                (0, i),
                Observation::new(axis, 100_000 * i as u64, q, 0.0, effort).holding(),
            );
        }
        let mut identified = identify_with_payload(
            &recording.into_samples(),
            &model,
            &Settings {
                axis: Some(axis),
                ..Settings::default()
            },
            &ServoTuning::default(),
            Some(&payload),
        );
        let fit = identified.pop().unwrap();
        let hold = fit.hold_residual.unwrap();
        assert_eq!(hold.samples, 3);
        close(hold.mean, -0.12);
        close(hold.rms, 0.12);
        assert_eq!(fit.samples, 0);
        assert!(fit.positive.is_none() && fit.negative.is_none());
    }

    #[test]
    fn automatic_fit_reserves_only_a_trip_with_usable_coverage_on_every_leg() {
        let model = Kinematics::load("right").unwrap();
        let settings = Settings {
            axis: Some(1),
            auto_optimize: true,
            ..Settings::default()
        };
        let mut recording = ObservationRecording::new(960, 9);
        for leg in 0..9 {
            let direction = if leg % 3 == 1 { -1.0 } else { 1.0 };
            let velocity = direction * (0.014 + 0.008 * (leg / 3) as f64);
            for step in 0..24 {
                let mut q = [0.3, 0.7, 1.1, 0.9, -0.4, 0.2, -0.3];
                q[1] += step as f64 * 0.01 * velocity;
                let torque = model.gravity(&q).unwrap()[1] + 0.12 * (velocity / 0.02).tanh();
                recording.push(
                    (0, leg),
                    Observation::new(1, (leg * 100 + step) as u64 * 10_000, q, velocity, torque)
                        .with_reference_velocity(velocity),
                );
            }
        }
        let observations = recording.into_samples();
        let fit = |observations: &[Observation]| {
            identify_with_payload(
                observations,
                &model,
                &settings,
                &ServoTuning::default(),
                None,
            )
            .pop()
            .unwrap()
            .validation
            .unwrap()
        };
        assert_eq!(fit(&observations).held_out_samples, 3 * 22);
        let incomplete = observations
            .into_iter()
            .filter(|sample| sample.group.1 != 1 && sample.group.1 != 4 && sample.group.1 != 7)
            .collect::<Vec<_>>();
        assert_eq!(fit(&incomplete).held_out_samples, 0);
    }

    #[test]
    fn friction_and_metrics_exclude_the_interval_without_feedback() {
        let mut recording = ObservationRecording::new(32, 1);
        let mut metrics = Collector::new(0, [0.0; 7]);
        for (start_us, velocity) in [(0, 0.02), (700_000, -0.02)] {
            recording.break_window();
            metrics.break_window();
            for i in 0..=5 {
                let at_us = start_us + i * 20_000;
                let mut q = [0.0; 7];
                q[0] = velocity * (i as f64 * 0.02);
                recording.push((0, 0), Observation::new(0, at_us, q, velocity, 0.0));
                metrics.observe(at_us, q, q, true);
            }
        }
        let measured = recording.into_samples();
        assert_eq!(measured.len(), 12);
        for sample in measured {
            let (acceleration, weight) = sample.acceleration_and_weight().unwrap();
            assert_eq!(
                acceleration, 0.0,
                "velocity from the other side of a feedback gap"
            );
            assert!(weight <= 0.04);
        }
        assert_eq!(metrics.finish().unwrap().valid_ms, 200);
    }

    #[test]
    fn subsampling_keeps_original_feedback_neighbors_for_acceleration_and_fit() {
        let mut recording = ObservationRecording::new(90_000, 63);
        let omega = std::f64::consts::TAU;
        for i in 0..24_000 {
            let t = i as f64 * 0.01;
            let velocity = 0.06 * (omega * t).sin();
            let acceleration = 0.06 * omega * (omega * t).cos();
            let effort = 0.3 * (velocity / 0.017).tanh() + 0.2 * velocity + 0.2 * acceleration;
            recording.push(
                (0, 0),
                Observation::new(0, i * 10_000, [0.0; 7], velocity, effort),
            );
        }
        let retained = recording.into_samples();
        assert_eq!(retained.len(), 90_000 / 63);
        let samples: Vec<_> = retained
            .iter()
            .map(|s| {
                let (acceleration, weight) = s.acceleration_and_weight().unwrap();
                let analytic = 0.06 * omega * (omega * s.at_us as f64 / 1_000_000.0).cos();
                assert!((acceleration - analytic).abs() < 0.001);
                assert!(
                    weight <= 0.02 + 1e-12,
                    "sampling gaps must not become derivative intervals"
                );
                friction::Sample {
                    velocity: s.velocity,
                    acceleration,
                    effort: s.effort,
                    weight,
                }
            })
            .collect();
        let fit = friction::identify(0, &samples, 0.017, 1.0);
        assert!((fit.inertia - 0.2).abs() < 0.002, "I={}", fit.inertia);
        for direction in [fit.positive, fit.negative] {
            let direction = direction.unwrap();
            assert!(
                (direction.curve.viscous - 0.2).abs() < 0.002,
                "B={}",
                direction.curve.viscous
            );
            assert!(direction.rmse < 0.001);
        }

        let mut boundaries = ObservationRecording::new(4, 2);
        boundaries.push((0, 0), Observation::new(0, 0, [0.0; 7], 1.0, 0.0));
        boundaries.push((0, 0), Observation::new(0, 10_000, [0.0; 7], 2.0, 0.0));
        boundaries.push((0, 1), Observation::new(0, 1_000_000, [0.0; 7], -10.0, 0.0));
        boundaries.push((0, 1), Observation::new(0, 1_010_000, [0.0; 7], -9.0, 0.0));
        for sample in boundaries.into_samples() {
            assert_eq!(sample.acceleration_and_weight(), Some((100.0, 0.01)));
        }
    }

    #[test]
    fn measured_j2_constant_speed_jog_retains_velocity_ripple() {
        // Two clocks from the offline capture. Pair each encoder sample to the most
        // recent completed write at its receive time. Only J2 was selected.
        let mut sent = Vec::new();
        let mut collector = Collector::new(1, [0.0; 7]);
        let mut last_feedback = None;
        for row in include_str!("../tests/fixtures/j2-low-speed.csv")
            .lines()
            .skip(1)
        {
            let mut fields = row.split(',');
            let sampled_ms: u64 = fields.next().unwrap().parse().unwrap();
            let age_ms: u64 = fields.next().unwrap().parse().unwrap();
            let sent_ms: u64 = fields.next().unwrap().parse().unwrap();
            let command: f64 = fields.next().unwrap().parse().unwrap();
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            sent.push((sent_ms, command));
            let feedback_ms = sampled_ms - age_ms;
            if last_feedback.is_some_and(|t| t >= feedback_ms) {
                continue;
            }
            if let Some(&(sent_ms, q)) = sent.iter().rev().find(|(t, _)| *t <= feedback_ms) {
                last_feedback = Some(feedback_ms);
                collector.observe_sent(
                    feedback_ms * 1000,
                    sent_ms * 1000,
                    point(1, q),
                    point(1, measured),
                    f64::NAN,
                    true,
                );
            }
        }
        let actual = collector.finish().unwrap();
        let smoothness = actual.smoothness.unwrap();
        let motion = actual.motion.unwrap();
        // A separate position-difference calculation on these CSV rows gives
        // 19 velocity windows, 15 adjacent pairs at comparable signed speeds.
        assert_eq!(actual.windows, 19);
        assert_eq!(smoothness.windows, 15);
        assert!((smoothness.ripple_rms - 0.02658486706419912).abs() < 1e-9);
        assert!(motion.pursuit_peak.unwrap() > 0.025);
        assert!(motion.start.is_none() && motion.reversal.is_none());
        assert!(motion.peak_effort.is_none());
    }

    #[test]
    fn measured_lag_uses_transmit_completion_and_ignores_static_offset() {
        let mut collector = Collector::new(1, [0.0; 7]);
        let trajectory = |ms: u64| {
            let travel = ms.saturating_sub(200);
            (travel.min(400) as f64 - travel.saturating_sub(400) as f64) * 0.0001
        };
        for ms in (0_u64..=1000).step_by(10) {
            let sent_ms = ms.saturating_sub(3);
            let command = trajectory(ms);
            let measured = trajectory(ms.saturating_sub(50)) - 0.02;
            collector.observe_sent(
                ms * 1000,
                sent_ms * 1000,
                point(1, command),
                point(1, measured),
                -2.0,
                ms > 200,
            );
        }
        let motion = collector.finish().unwrap().motion.unwrap();
        let start = motion.start.unwrap();
        let reversal = motion.reversal.unwrap();
        assert_eq!(start.samples, 1);
        assert_eq!(start.mean_ms, 53.0);
        assert_eq!(reversal.samples, 1);
        assert_eq!(reversal.mean_ms, 53.0);
        let hold = motion.hold.unwrap();
        assert_eq!(hold.samples, 11);
        close(hold.position_bias, 0.02);
        close(hold.effort_mean, -2.0);
        assert_eq!(motion.peak_effort, Some(2.0));
    }

    #[test]
    fn fresh_clock_gaps_discard_pending_onset_and_stale_torque() {
        let mut collector = Collector::new(1, [0.0; 7]);
        let mut pair = |rx, tx, command, feedback, effort, moving| {
            collector.observe_sent(
                rx,
                tx,
                point(1, command),
                point(1, feedback),
                effort,
                moving,
            );
        };
        pair(0, 0, 0.0, 0.0, 0.0, false);
        pair(10_000, 8_000, 0.001, 0.0, 1.0, true);
        pair(10_000, 9_000, 0.002, 0.0, 99.0, true); // Duplicate RX.
        pair(20_000, 25_000, 0.002, 0.0, 99.0, true); // Unfinished TX.
        pair(300_000, 299_000, 0.03, 0.027, 2.0, true);
        pair(350_000, 348_000, 0.035, 0.032, 3.0, true);
        pair(400_000, 398_000, 0.04, 0.037, -4.0, true);
        pair(410_000, 380_000, 0.041, 0.038, 99.0, true); // Retrograde TX.
        let motion = collector.finish().unwrap().motion.unwrap();
        assert_eq!(motion.samples, 5);
        assert!(motion.start.is_none() && motion.reversal.is_none());
        assert_eq!(motion.peak_effort, Some(4.0));
    }

    #[test]
    fn stopped_hold_keeps_diagnostics_without_a_comparable_motion_window() {
        let mut collector = Collector::new(1, [0.0; 7]);
        for at_us in [0, 50_000, 100_000, 150_000] {
            collector.observe_sent(at_us, at_us, point(1, 0.0), point(1, -0.01), 0.3, false);
        }
        let partial = collector.finish().unwrap();
        assert_eq!(partial.windows, 0);
        assert!(!metrics_valid(&partial));
        assert!(auto_joint_ripple(&partial).is_none());
        let hold = partial.motion.unwrap().hold.unwrap();
        assert_eq!(hold.samples, 2);
        close(hold.position_bias, 0.01);
    }

    fn point(axis: usize, selected: f64) -> [f64; 7] {
        let mut point = [0.0; 7];
        point[axis] = selected;
        point
    }

    fn steady(windows: u64, step_us: u64, reference_speed: f64, measured_speed: f64) -> Collector {
        let mut collector = Collector::new(3, [0.0; 7]);
        for sample in 0..=windows {
            let at_us = sample * step_us;
            let seconds = at_us as f64 / 1_000_000.0;
            collector.observe(
                at_us,
                point(3, seconds * reference_speed),
                point(3, seconds * measured_speed),
                true,
            );
        }
        collector
    }

    #[test]
    fn collector_accepts_one_real_position_window_without_a_minimum_trial_duration() {
        let mut collector = Collector::new(3, [0.0; 7]);
        assert!(collector.finish().is_none());
        collector.observe(0, point(3, 0.0), point(3, 0.0), true);
        collector.observe(99_999, point(3, 0.002), point(3, 0.0015), true);
        assert!(collector.finish().is_none());
        collector.observe(140_000, point(3, 0.0028), point(3, 0.0021), true);
        let actual = collector.finish().unwrap();
        assert_eq!((actual.windows, actual.valid_ms), (1, 140));
        close(actual.velocity_rms, 0.005);
        let sparse = steady(1, 200_000, 0.02, 0.02).finish().unwrap();
        assert_eq!((sparse.windows, sparse.valid_ms), (1, 200));
        close(sparse.velocity_rms, 0.0);
    }

    // Alternate the observed velocity error on successive 100 ms windows.
    // Both displacement and velocity below come from positions passed to Collector.
    fn ripple_leg(c: &mut Collector, speed: f64, amplitude: f64, windows: u64) {
        measured_leg(c, speed, speed, 0.0, amplitude, windows);
    }

    fn measured_leg(
        c: &mut Collector,
        command_speed: f64,
        measured_speed: f64,
        offset: f64,
        amplitude: f64,
        windows: u64,
    ) {
        c.break_window();
        for i in 0..=windows {
            let seconds = i as f64 * 0.1;
            let command = seconds * command_speed;
            let feedback = seconds * measured_speed + offset + (i % 2) as f64 * amplitude * 0.1;
            c.observe(i * WINDOW_US, point(3, command), point(3, feedback), true);
        }
    }

    fn ripple_metrics(speed: f64, amplitude: f64) -> Metrics {
        let mut collector = Collector::new(3, [0.0; 7]);
        ripple_leg(&mut collector, speed, amplitude, 12);
        collector.finish().unwrap()
    }

    fn round_trip(measured_speed: f64, offset: f64, amplitude: f64) -> Metrics {
        let mut c = Collector::new(3, [0.0; 7]);
        for sign in [1.0, -1.0] {
            measured_leg(
                &mut c,
                sign * 0.02,
                sign * measured_speed,
                sign * offset,
                sign * amplitude,
                12,
            );
        }
        c.finish().unwrap()
    }

    #[test]
    fn ripple_distinguishes_bias_from_jitter_and_requires_real_motion() {
        let bias = steady(12, WINDOW_US, 0.02, 0.018).finish().unwrap();
        let jitter = ripple_metrics(0.02, 0.002);
        close(bias.velocity_rms, jitter.velocity_rms);
        close(auto_ripple(&bias).unwrap(), 0.0);
        close(auto_ripple(&jitter).unwrap(), 0.004);
        let (before, after) = auto_ripple_pair(&bias, &bias).unwrap();
        close(before, after);
        assert!(auto_improvement(&bias, &bias).is_none());
        for (reference, measured) in [(0.0, 0.002), (0.02, 0.0), (0.02, -0.02)] {
            let stationary_or_reversed =
                steady(12, WINDOW_US, reference, measured).finish().unwrap();
            assert!(auto_ripple(&stationary_or_reversed).is_none());
            assert!(auto_improvement(&jitter, &stationary_or_reversed).is_none());
        }
    }

    #[test]
    fn fresh_10ms_feedback_can_share_the_last_command_without_losing_ripple_pairs() {
        let mut c = Collector::new(3, [0.0; 7]);
        for tick in 0..=200 {
            let feedback = tick as f64 * 0.0002;
            let command = (tick / 2) as f64 * 0.0004;
            c.observe(tick * 10_000, point(3, command), point(3, feedback), true);
        }
        let smooth = c.finish().unwrap().smoothness.unwrap();
        assert_eq!((smooth.windows, smooth.bands.len()), (19, 1));
        close(smooth.ripple_rms, 0.0);
    }

    #[test]
    fn tracking_repeatability_measures_one_sample_shifts_without_crossing_gaps() {
        let mut c = Collector::new(3, [0.0; 7]);
        let observe = |c: &mut Collector, at_us: u64, error: f64| {
            let reference = at_us as f64 * 0.02 / 1_000_000.0;
            c.observe(
                at_us,
                point(3, reference),
                point(3, reference - error),
                true,
            );
        };
        observe(&mut c, 0, 0.0);
        observe(&mut c, 40_000, 0.003);
        assert!(c.finish().is_none());
        observe(&mut c, 100_000, 0.004);
        observe(&mut c, 150_000, 0.005);
        observe(&mut c, 200_000, 0.012);
        // Successive errors change by 3, 1, 1 and 7 mrad.
        close(
            c.finish().unwrap().tracking_repeatability.unwrap(),
            0.001 * (60.0_f64 / 4.0).sqrt(),
        );
        observe(&mut c, 240_000, 1.0);
        c.break_window(); // discard the incomplete interval
        observe(&mut c, 400_000, 0.006);
        observe(&mut c, 500_000, 0.008);
        let metrics = c.finish().unwrap();
        let expected = 0.001 * (64.0_f64 / 5.0).sqrt();
        close(metrics.tracking_repeatability.unwrap(), expected);
        close(
            serde_json::to_value(&metrics).unwrap()["tracking_repeatability"]
                .as_f64()
                .unwrap(),
            expected,
        );
    }

    #[test]
    fn ripple_never_bridges_reversals_pauses_feedback_gaps_or_leg_boundaries() {
        let mut c = steady(3, WINDOW_US, 0.02, 0.01);
        let mut observe = |t, q, measured| c.observe(t, point(3, q), point(3, measured), true);
        // This window reverses inside the window but still has positive net displacement.
        observe(350_000, 0.008, 0.030);
        observe(400_000, 0.007, 0.005);
        observe(500_000, 0.005, 0.004);
        observe(600_000, 0.003, 0.003);
        observe(700_000, 0.003, 0.003);
        observe(800_000, 0.001, 0.002);
        observe(1_100_000, -0.005, -0.05);
        observe(1_200_000, -0.007, -0.051);
        c.break_window();
        c.observe(1_300_000, point(3, 0.1), point(3, -1.0), true);
        c.observe(1_400_000, point(3, 0.098), point(3, -0.9), true);
        let smooth = c.finish().unwrap().smoothness.unwrap();
        assert_eq!(smooth.windows, 3); // two initial pairs and one in reverse
        close(smooth.ripple_rms, 0.0);
    }

    #[test]
    fn auto_screening_matches_speed_direction_and_weights_each_run_equally() {
        let make = |slow, fast| {
            let mut c = Collector::new(3, [0.0; 7]);
            ripple_leg(&mut c, 0.01, 0.004, slow);
            ripple_leg(&mut c, 0.04, 0.001, fast);
            c.finish().unwrap()
        };
        let baseline = make(30, 5);
        let candidate = make(5, 30);
        assert!(auto_ripple(&candidate).unwrap() < auto_ripple(&baseline).unwrap());
        let (before, after) = auto_ripple_pair(&baseline, &candidate).unwrap();
        close(before, after);
        assert!(auto_improvement(&baseline, &candidate).is_none());
        for speed in [-0.01, 0.08] {
            assert!(auto_ripple_pair(&baseline, &ripple_metrics(speed, 0.0)).is_none());
        }
        let boundary = 2.0_f64.powf(-5.875);
        let a = ripple_metrics(boundary * 0.999, 0.002);
        let b = ripple_metrics(boundary * 1.001, 0.001);
        assert_ne!(speed_band(boundary * 0.999), speed_band(boundary * 1.001));
        let (before, after) = auto_ripple_pair(&a, &b).unwrap();
        close(1.0 - after / before, 0.5);
    }

    #[test]
    fn confirmation_measures_noise_from_two_baselines_and_checks_position_tracking() {
        let baseline = round_trip(0.02, 0.0, 0.008);
        let repeat = round_trip(0.02, 0.0, 0.006);
        let marginal = round_trip(0.02, 0.0, 0.005);
        assert!(auto_improvement(&repeat, &marginal).is_some());
        assert!(auto_confirm(&baseline, &repeat, &marginal).is_none());
        let mut confirmed = round_trip(0.02, 0.0, 0.003);
        close(auto_confirm(&baseline, &repeat, &confirmed).unwrap(), 0.5);
        confirmed.tracking_rms = baseline.tracking_rms * 10.0;
        assert!(auto_confirm(&baseline, &repeat, &confirmed).is_none());
    }

    #[test]
    fn confirmation_uses_baseline_repeats_to_limit_peak_effort_and_error() {
        let with_effort = |mut metrics: Metrics, peak_effort| {
            metrics.motion = Some(MotionDiagnostics {
                source: "serial_tx_complete_feedback_receipt".into(),
                samples: 50,
                start: None,
                reversal: None,
                pursuit_peak: None,
                peak_effort,
                hold: None,
            });
            metrics
        };
        let first = with_effort(round_trip(0.02, 0.0, 0.008), Some(1.0));
        let repeat = with_effort(round_trip(0.02, 0.0, 0.007), Some(1.1));
        let mut candidate = with_effort(round_trip(0.02, 0.0, 0.003), Some(1.19));
        assert!(auto_confirm(&first, &repeat, &candidate).is_some());
        candidate.motion.as_mut().unwrap().peak_effort = Some(1.21);
        assert!(auto_confirm(&first, &repeat, &candidate).is_none());
        candidate.motion.as_mut().unwrap().peak_effort = None;
        assert!(auto_confirm(&first, &repeat, &candidate).is_none());
        candidate.motion.as_mut().unwrap().peak_effort = Some(1.0);
        candidate.tracking_peak = first.tracking_peak.max(repeat.tracking_peak) * 3.0;
        assert!(auto_confirm(&first, &repeat, &candidate).is_none());
    }

    #[test]
    fn confirmation_rejects_a_candidate_that_drops_a_reproduced_speed() {
        let full_route = |amplitude| {
            let mut collector = Collector::new(3, [0.0; 7]);
            for speed in [0.02, -0.02, 0.06, -0.06] {
                ripple_leg(&mut collector, speed, amplitude, 20);
            }
            collector.finish().unwrap()
        };
        let first = full_route(0.008);
        let repeat = full_route(0.007);
        let after = full_route(0.003);
        assert!(auto_confirm(&first, &repeat, &after).is_some());
        let mut incomplete = after.clone();
        let smoothness = incomplete.smoothness.as_mut().unwrap();
        smoothness
            .bands
            .retain(|band| band.reference_velocity.abs() < 0.04);
        smoothness.windows = smoothness.bands.iter().map(|band| band.windows).sum();
        assert!(joint_ripples([&first, &repeat, &incomplete]).is_some());
        assert!(auto_confirm(&first, &repeat, &incomplete).is_none());
    }

    #[test]
    fn joint_confirmation_requires_matching_forward_and_reverse_motion_in_all_three_runs() {
        let baseline = round_trip(0.02, 0.0, 0.008);
        let repeat = round_trip(0.02, 0.0, 0.007);
        let candidate = round_trip(0.02, 0.0, 0.003);
        assert!(auto_confirm(&baseline, &repeat, &candidate).is_some());
        for return_speed in [None, Some(0.0), Some(0.02), Some(-0.10)] {
            let incomplete = |amplitude| {
                let mut c = Collector::new(3, [0.0; 7]);
                ripple_leg(&mut c, 0.02, amplitude, 12);
                if let Some(speed) = return_speed {
                    // No reverse frames, a stuck encoder, travel in the wrong
                    // direction, or a reverse leg with no comparable speed.
                    let command = if speed == -0.10 { speed } else { -0.02 };
                    measured_leg(&mut c, command, speed, 0.0, 0.0, 12);
                }
                c.finish().unwrap()
            };
            assert!(auto_confirm(&incomplete(0.008), &repeat, &candidate).is_none());
            assert!(auto_confirm(&baseline, &incomplete(0.007), &candidate).is_none());
            assert!(auto_confirm(&baseline, &repeat, &incomplete(0.003)).is_none());
            assert!(auto_improvement(&baseline, &incomplete(0.003)).is_none());
            assert!(auto_improvement(&incomplete(0.008), &candidate).is_none());
            // A different reverse speed is observable in isolation but still
            // does not supply matching reverse evidence for screening.
            assert_eq!(
                auto_joint_ripple(&incomplete(0.003)).is_some(),
                return_speed == Some(-0.10)
            );
            if return_speed != Some(-0.10) {
                // The same missing or stalled return leg in all three runs
                // must not be mistaken for three consistent measurements.
                assert!(
                    auto_confirm(&incomplete(0.008), &incomplete(0.007), &incomplete(0.003))
                        .is_none()
                );
            }
        }
        for speed in [0.02, -0.02] {
            let one_way = ripple_metrics(speed, 0.008);
            let smoother = ripple_metrics(speed, 0.003);
            assert!(auto_confirm(&one_way, &one_way, &smoother).is_none());
            let (before, after) = auto_ripple_pair(&one_way, &smoother).unwrap();
            assert!(after < before);
        }
    }

    #[test]
    fn one_way_baseline_or_candidate_cannot_displace_a_measured_round_trip() {
        let bidirectional = round_trip(0.02, 0.0, 0.008);
        let one_way = ripple_metrics(0.02, 0.015);
        assert!(auto_ripple(&one_way).unwrap() > auto_joint_ripple(&bidirectional).unwrap());
        assert!(auto_joint_ripple(&one_way).is_none());

        let reference = Trial {
            metrics: Some(bidirectional),
            ..trial(0, 0.0, 0.0)
        };
        let one_way = Trial {
            metrics: Some(ripple_metrics(0.02, 0.0)),
            ..trial(1, 0.0, 0.0)
        };
        let measured = Trial {
            metrics: Some(round_trip(0.02, 0.0, 0.004)),
            ..trial(2, 0.0, 0.0)
        };
        assert!(auto_recommend(&reference, std::slice::from_ref(&one_way)).is_none());
        assert_eq!(auto_recommend(&reference, &[one_way, measured]), Some(2));
    }

    #[test]
    fn position_regression_is_limited_by_baseline_sampling_or_retest_variation() {
        let mut initial = round_trip(0.02, 0.0, 0.008);
        let sampling = initial.tracking_repeatability.unwrap();
        assert!(sampling > 1e-6);
        let mut candidate = round_trip(0.02, 0.0, 0.003);
        candidate.tracking_repeatability = Some(1.0); // cannot relax its own check
        candidate.tracking_rms = initial.tracking_rms + sampling;
        assert!(auto_improvement(&initial, &candidate).is_some());
        candidate.tracking_rms += sampling * 0.01;
        assert!(auto_improvement(&initial, &candidate).is_none());
        for repeat_difference in [0.25 * sampling, 2.0 * sampling] {
            let mut repeat = initial.clone();
            repeat.tracking_rms += repeat_difference;
            candidate.tracking_rms = repeat.tracking_rms + sampling.max(repeat_difference);
            assert!(auto_confirm(&initial, &repeat, &candidate).is_some());
            candidate.tracking_rms += sampling * 0.01;
            assert!(auto_confirm(&initial, &repeat, &candidate).is_none());
        }
        initial.tracking_repeatability = None;
        candidate.tracking_rms = initial.tracking_rms + sampling * 0.1;
        assert!(auto_improvement(&initial, &candidate).is_none());
    }

    #[test]
    fn cartesian_comparison_keeps_moving_evidence_when_a_weak_band_stalls_or_reverses() {
        for weak_speed in [0.0, -0.002] {
            let mut before = Collector::new(3, [0.0; 7]);
            let mut after = Collector::new(3, [0.0; 7]);
            ripple_leg(&mut before, 0.002, 0.001, 4);
            measured_leg(&mut after, 0.002, weak_speed, 0.0, 0.0, 4);
            ripple_leg(&mut before, 0.02, 0.004, 20);
            ripple_leg(&mut after, 0.02, 0.002, 20);
            let (before, after) = (before.finish().unwrap(), after.finish().unwrap());
            let (b, a) = auto_ripple_pair(&before, &after).unwrap();
            close(b, 0.008);
            close(a, 0.004);
            let (a_reverse, b_reverse) = auto_ripple_pair(&after, &before).unwrap();
            close(a_reverse, a);
            close(b_reverse, b);
        }
    }

    #[test]
    fn screening_rejects_smooth_lag_and_prefers_improved_velocity_and_position() {
        let trial_at = |index, speed, offset, ripple| Trial {
            metrics: Some(round_trip(speed, offset, ripple)),
            ..trial(index, 0.0, 0.0)
        };
        let baseline = trial_at(0, 0.02, -0.007, 0.004);
        let lagging = trial_at(1, 0.002, 0.0, 0.0);
        let slower = trial_at(2, 0.014, 0.0, 0.0);
        let accurate = trial_at(3, 0.02, -0.003, 0.002);
        let base = baseline.metrics.as_ref().unwrap();
        assert!(auto_ripple(lagging.metrics.as_ref().unwrap()).unwrap() < ROUND_OFF);
        assert!(auto_improvement(base, lagging.metrics.as_ref().unwrap()).is_none());
        let gain = |t: &Trial| auto_improvement(base, t.metrics.as_ref().unwrap()).unwrap();
        assert!(gain(&slower) > gain(&accurate));
        assert_eq!(
            auto_recommend(&baseline, std::slice::from_ref(&lagging)),
            None
        );
        assert_eq!(
            auto_recommend(&baseline, &[lagging, slower.clone(), accurate.clone()]),
            Some(3)
        );
        assert_eq!(auto_recommend(&baseline, &[accurate, slower]), Some(3));
    }

    #[test]
    fn collector_uses_position_windows_despite_microsecond_packet_jitter() {
        let mut collector = Collector::new(3, [0.0; 7]);
        collector.observe(0, point(3, 0.0), point(3, -0.001), true);
        for window in 1..=24 {
            let at_us = window * 100_000;
            let before = (at_us - 1) as f64 / 1_000_000.0;
            collector.observe(
                at_us - 1,
                point(3, before * 0.02),
                point(3, before * 0.018 - 0.001 + 0.00005),
                true,
            );
            let seconds = at_us as f64 / 1_000_000.0;
            collector.observe(
                at_us,
                point(3, seconds * 0.02),
                point(3, seconds * 0.018 - 0.001),
                true,
            );
        }
        let actual = collector.finish().unwrap();
        assert_eq!((actual.windows, actual.valid_ms), (24, 2400));
        close(actual.velocity_rms, 0.002);
        close(actual.tracking_peak, 0.0058);
    }

    fn assert_interrupt_breaks_window(
        event_us: u64,
        moving: bool,
        bad_reference: bool,
        bad_measured: bool,
    ) {
        let mut collector = steady(20, 100_000, 0.02, 0.02);
        collector.observe(2_050_000, point(3, 0.041), point(3, 0.041), true);
        let mut reference = point(3, 0.041);
        let mut measured = point(3, 0.141);
        if bad_reference {
            reference[6] = f64::NAN;
        }
        if bad_measured {
            measured[0] = f64::INFINITY;
        }
        collector.observe(event_us, reference, measured, moving);
        let next = 2_100_000.max(event_us + 50_000);
        collector.observe(next, point(3, 0.042), point(3, 0.142), true);
        collector.observe(next + 100_000, point(3, 0.044), point(3, 0.144), true);
        let actual = collector.finish().unwrap();
        assert_eq!(actual.windows, 21);
        // A finite discontinuity frame may itself anchor the new window.
        assert!(
            (2100..=2160).contains(&actual.valid_ms),
            "valid_ms={}",
            actual.valid_ms
        );
        close(actual.velocity_rms, 0.0);
        close(actual.tracking_peak, 0.1);
    }

    #[test]
    fn collector_breaks_windows_on_stops_duplicates_and_backwards_times() {
        assert_interrupt_breaks_window(2_060_000, false, false, false);
        assert_interrupt_breaks_window(2_050_000, true, false, false);
        assert_interrupt_breaks_window(2_040_000, true, false, false);
    }

    #[test]
    fn collector_uses_actual_elapsed_time_for_sparse_moving_feedback() {
        for interval_us in [300_000, 350_001, 2_000_000] {
            let mut collector = steady(20, 100_000, 0.02, 0.02);
            let at_us = 2_000_000 + interval_us;
            let reference = 0.02 * at_us as f64 / 1_000_000.0;
            collector.observe(at_us, point(3, reference), point(3, reference), true);
            let actual = collector.finish().unwrap();
            assert_eq!((actual.windows, actual.valid_ms), (21, at_us / 1000));
            close(actual.velocity_rms, 0.0);
        }
    }

    #[test]
    fn collector_excludes_a_long_stationary_period_and_restarts_after_it() {
        let mut collector = steady(20, 100_000, 0.02, 0.02);
        let before = serde_json::to_value(collector.finish()).unwrap();
        for sample in 21..=60 {
            collector.observe(sample * 100_000, point(3, 10.0), point(3, -10.0), false);
        }
        assert_eq!(serde_json::to_value(collector.finish()).unwrap(), before);
        collector.observe(6_100_000, point(3, 0.0), point(3, 0.1), true);
        collector.observe(6_200_000, point(3, 0.002), point(3, 0.102), true);
        let actual = collector.finish().unwrap();
        assert_eq!((actual.windows, actual.valid_ms), (21, 2100));
        close(actual.velocity_rms, 0.0);
        close(actual.tracking_peak, 0.1);
    }

    #[test]
    fn collector_ignores_nonfinite_values_on_any_axis_and_preserves_valid_aggregates() {
        assert_interrupt_breaks_window(2_060_000, true, true, false);
        assert_interrupt_breaks_window(2_060_000, true, false, true);
        let mut collector = steady(20, 100_000, 0.02, 0.02);
        let before = serde_json::to_value(collector.finish()).unwrap();
        collector.observe(2_050_000, [f64::NEG_INFINITY; 7], [f64::NAN; 7], true);
        assert_eq!(serde_json::to_value(collector.finish()).unwrap(), before);
        for (axis, initial) in [(7, [0.0; 7]), (0, [f64::NAN; 7])] {
            let mut invalid = Collector::new(axis, initial);
            for sample in 0..=25 {
                invalid.observe(sample * 100_000, [0.0; 7], [0.0; 7], true);
            }
            assert!(invalid.finish().is_none());
        }
    }

    #[test]
    fn collector_tracks_selected_position_error_and_other_axis_initial_drift() {
        let initial = [0.5, -0.4, 0.3, -0.2, 0.1, 0.0, 0.7];
        let mut collector = Collector::new(3, initial);
        for sample in 0..=20 {
            let mut reference = initial;
            let mut measured = initial;
            reference[3] += sample as f64 * 0.002;
            measured[3] = reference[3] - 0.004;
            measured[6] += sample as f64 * 0.0005;
            // The other reference follows its measured drift; compare with initial instead.
            reference[6] = measured[6];
            collector.observe(sample * 100_000, reference, measured, true);
        }
        let actual = collector.finish().unwrap();
        close(actual.velocity_rms, 0.0);
        close(actual.tracking_rms, 0.004);
        close(actual.tracking_peak, 0.004);
        close(actual.other_peak, 0.01);
    }

    #[test]
    fn smooth_and_quantized_tracking_outperform_stall_then_catch_up() {
        let mut smooth = Collector::new(3, [0.0; 7]);
        let mut quantized = Collector::new(3, [0.0; 7]);
        let mut stalled = Collector::new(3, [0.0; 7]);
        for sample in 0..=240 {
            let reference = sample as f64 * 0.0002;
            smooth.observe(
                sample * 10_000,
                point(3, reference),
                point(3, reference * 0.9),
                true,
            );
            quantized.observe(
                sample * 10_000,
                point(3, reference),
                point(3, (reference / 0.000125).round() * 0.000125),
                true,
            );
            stalled.observe(
                sample * 10_000,
                point(3, reference),
                point(3, (sample / 20) as f64 * 0.004),
                true,
            );
        }
        let smooth = smooth.finish().unwrap();
        let quantized = quantized.finish().unwrap();
        let stalled = stalled.finish().unwrap();
        close(smooth.velocity_rms, 0.002);
        close(quantized.velocity_rms, 0.0);
        assert!(quantized.tracking_peak > 0.00001 && quantized.tracking_peak < 0.000063);
        close(stalled.velocity_rms, 0.02);
        assert!(smooth.velocity_rms < stalled.velocity_rms);
        close(stalled.tracking_peak, 0.0038);
    }

    fn trial(index: usize, velocity_rms: f64, tracking_rms: f64) -> Trial {
        Trial {
            index,
            space: "joint".into(),
            metrics_by_joint: None,
            phase: if index == 0 { "baseline" } else { "candidate" }.into(),
            axis: Some(3),
            config: ServoTuning::default(),
            metrics: Some(Metrics {
                smoothness: None,
                motion: None,
                tracking_repeatability: None,
                windows: 1,
                valid_ms: 100,
                velocity_rms,
                tracking_rms,
                tracking_peak: tracking_rms * 2.0,
                other_peak: 0.002,
            }),
        }
    }

    #[test]
    fn score_normalizes_each_rms_before_combining_velocity_and_tracking() {
        let baseline = trial(0, 0.004, 0.005).metrics.unwrap();
        let candidate = trial(1, 0.002, 0.004).metrics.unwrap();
        close(score(&baseline, &baseline), 1.0);
        close(score(&baseline, &candidate), 0.6 * 0.5 + 0.4 * 0.8);
        let mut rescaled_baseline = baseline.clone();
        let mut rescaled_candidate = candidate.clone();
        rescaled_baseline.velocity_rms *= 1000.0;
        rescaled_candidate.velocity_rms *= 1000.0;
        rescaled_baseline.tracking_rms *= 0.001;
        rescaled_candidate.tracking_rms *= 0.001;
        close(
            score(&rescaled_baseline, &rescaled_candidate),
            score(&baseline, &candidate),
        );
    }

    #[test]
    fn measured_report_values_recommend_fc_point_two_despite_small_velocity_improvement() {
        // Measured RMS values exercise the tradeoff: Fc=0.1 wins on velocity,
        // while Fc=0.2 wins overall with about 38% less position error.
        let mut baseline = trial(0, 0.010828694820050612, 0.005910435712582818);

        baseline.metrics.as_mut().unwrap().windows = 184;
        baseline.metrics.as_mut().unwrap().valid_ms = 20_599;
        let mut low_friction = trial(1, 0.010345783198140366, 0.004638951499589994);
        low_friction.config.friction_enabled = true;
        low_friction.config.joints[3].coulomb = 0.1;
        let mut high_friction = trial(2, 0.010688245119382338, 0.0036441167515515152);
        high_friction.config.friction_enabled = true;
        high_friction.config.joints[3].coulomb = 0.2;
        let mut feedforward = trial(3, 0.010893930573407125, 0.007077228086301605);
        feedforward.config.joints[3].velocity_ff = 0.75;
        let before = baseline.metrics.as_ref().unwrap();
        let after = high_friction.metrics.as_ref().unwrap();
        assert!((0.38..0.39).contains(&(1.0 - after.tracking_rms / before.tracking_rms)));
        assert!((0.01..0.02).contains(&(1.0 - after.velocity_rms / before.velocity_rms)));
        assert!(score(before, after) < score(before, low_friction.metrics.as_ref().unwrap()));
        assert_eq!(high_friction.config.joints[3].coulomb, 0.2);
        assert_eq!(
            recommend(&baseline, &[low_friction, high_friction, feedforward]),
            Some(2)
        );
    }

    #[test]
    fn recommendation_accepts_small_improvements_and_weighted_tradeoffs_without_peak_gates() {
        let baseline = trial(0, 1e-9, 2e-9);
        let mut candidate = trial(8, 0.99e-9, 2e-9);
        candidate.metrics.as_mut().unwrap().tracking_peak = 0.1;
        candidate.metrics.as_mut().unwrap().other_peak = 0.2;
        assert_eq!(recommend(&baseline, &[candidate]), Some(8));
        let candidate = trial(9, 1.1e-9, 1e-9);
        assert_eq!(recommend(&baseline, &[candidate]), Some(9));
    }

    #[test]
    fn recommendation_returns_real_trial_indices_with_stable_ties_and_no_change_is_none() {
        let baseline = trial(0, 0.004, 0.005);
        assert_eq!(
            recommend(
                &baseline,
                &[
                    trial(8, 0.003, 0.005),
                    trial(2, 0.002, 0.005),
                    trial(9, 0.002, 0.005)
                ]
            ),
            Some(2)
        );
        assert_eq!(
            recommend(&baseline, &[trial(8, 0.003, 0.005), trial(2, 0.003, 0.005)]),
            Some(8)
        );
        assert_eq!(
            recommend(&baseline, &[trial(1, 0.004, 0.005), trial(2, 0.005, 0.006)]),
            None
        );
        assert_eq!(recommend(&baseline, &[]), None);
    }

    #[test]
    fn zero_error_components_allow_improvement_in_the_other_component() {
        for (baseline, candidate) in [
            (trial(0, 0.0, 0.005), trial(1, 0.0, 0.004)),
            (trial(0, 0.004, 0.0), trial(1, 0.003, 0.0)),
        ] {
            close(
                score(
                    baseline.metrics.as_ref().unwrap(),
                    baseline.metrics.as_ref().unwrap(),
                ),
                1.0,
            );
            assert_eq!(recommend(&baseline, &[candidate]), Some(1));
        }
        let exact = trial(0, 0.0, 0.0);
        assert_eq!(recommend(&exact, &[trial(1, 0.0, 0.0)]), None);
        assert!(
            score(
                exact.metrics.as_ref().unwrap(),
                trial(1, 0.001, 0.0).metrics.as_ref().unwrap()
            )
            .is_infinite()
        );
    }

    #[test]
    fn recommendation_skips_missing_empty_and_invalid_measurements() {
        let baseline = trial(0, 0.004, 0.005);
        let good = trial(1, 0.002, 0.004);
        let mut missing = good.clone();
        missing.metrics = None;
        assert_eq!(recommend(&missing, std::slice::from_ref(&good)), None);
        assert_eq!(recommend(&baseline, &[missing]), None);
        for field in 0..6 {
            for invalid in [f64::NAN, f64::INFINITY, -0.1] {
                let mut bad = good.clone();
                let metrics = bad.metrics.as_mut().unwrap();
                match field {
                    0 => metrics.velocity_rms = invalid,
                    1 => metrics.tracking_rms = invalid,
                    2 => metrics.tracking_peak = invalid,
                    3 => metrics.other_peak = invalid,
                    4 => metrics.windows = 0,
                    _ => metrics.valid_ms = 0,
                }
                assert!(score(baseline.metrics.as_ref().unwrap(), metrics).is_infinite());
                assert_eq!(recommend(&baseline, &[bad.clone(), good.clone()]), Some(1));
                assert_eq!(recommend(&bad, std::slice::from_ref(&good)), None);
            }
        }
    }

    #[test]
    fn reduced_feedforward_is_scored_against_the_original_motion_reference() {
        let mut candidate = trial(1, 0.0, 0.0);
        candidate.config.joints[3].velocity_ff = 0.75;
        candidate.metrics = steady(24, 100_000, 0.02, 0.015).finish();
        close(candidate.metrics.as_ref().unwrap().velocity_rms, 0.005);
        assert_eq!(recommend(&trial(0, 0.002, 0.001), &[candidate]), None);
    }

    fn curve_point(t_ms: u32, trial: usize, axis: usize) -> Point {
        let reference = std::array::from_fn(|joint| t_ms as f64 * 0.00002 + joint as f64 * 0.01);
        Point {
            space: "joint".into(),
            t_ms,
            trial,
            axis,
            reference,
            command: (!t_ms.is_multiple_of(3)).then_some(reference.map(|q| q - 0.0001)),
            feedback: reference.map(|q| q - 0.001),
            velocity: [0.02; 7],
            feedback_velocity: [if t_ms.is_multiple_of(2) { -1.0 } else { 1.0 }; 7],
            feedback_age_ms: [(t_ms % 100) as u16; 7],
            command_at_ms: t_ms.checked_sub(4),
            effort: None,
            feedforward_effort: None,
            driver_temperature: None,
            winding_temperature: None,
        }
    }

    fn report(curves: Vec<Point>) -> Report {
        Report {
            id: "cal-test".into(),
            request_id: "request-test".into(),
            created_at_ms: 1_795_305_600_000,
            side: "left".into(),
            port: "offline-test".into(),
            settings: Settings {
                axis: Some(3),
                ..Settings::default()
            },
            center_reference: [0.0; 7],
            center_measured: [0.1; 7],
            tcp: Some(crate::kinematics::Pose {
                translation: [0.0, 0.0, 0.12],
                rotation: [0.0, 0.0, 0.0, 1.0],
            }),
            tool_payload: None,
            baseline: ServoTuning::default(),
            recommended: None,
            trials: vec![trial(0, 0.004, 0.005), trial(1, 0.004, 0.005)],
            outcome: "unchanged".into(),
            improvement: None,
            message: "测量完成，当前参数已保持".into(),
            fault: None,
            choices: vec![Choice {
                axis: 3,
                baseline_index: 0,
                candidate_index: 1,
                after_index: Some(2),
                velocity_change: 0.01,
                tracking_change: 0.38,
            }],
            sample_count: curves.len(),
            captured_samples: curves.len(),
            curves: Arc::new(curves),
            identification: Vec::new(),
        }
    }

    #[test]
    fn report_clones_and_unlimited_plots_share_the_curve_allocation() {
        let report = report((0..100).map(|i| curve_point(i * 20, 0, 3)).collect());
        let clone = report.clone();
        let full = report.for_plot(0);
        let ample_budget = report.for_plot(100);
        assert!(Arc::ptr_eq(&report.curves, &clone.curves));
        assert!(Arc::ptr_eq(&report.curves, &full.curves));
        assert!(Arc::ptr_eq(&report.curves, &ample_budget.curves));
    }

    #[test]
    fn bounded_recording_keeps_every_axis_leg_and_final_comparison() {
        let mut observations = Recording::new(630, 7 * 9);
        for axis in 0..7 {
            for leg in 0..9 {
                for sample in 0..1000 {
                    observations.push((axis, leg), (axis, leg, sample));
                }
            }
        }
        assert_eq!(observations.captured(), 63_000);
        let retained = observations.into_samples();
        assert_eq!(retained.len(), 630);
        for axis in 0..7 {
            for leg in 0..9 {
                let group: Vec<_> = retained
                    .iter()
                    .filter(|p| p.0 == axis && p.1 == leg)
                    .collect();
                assert_eq!(group.len(), 10);
                assert_eq!(group.first().unwrap().2, 0);
                assert_eq!(group.last().unwrap().2, 999);
                assert!(group.iter().all(|p| p.2 < 1000));
            }
        }

        let mut curves = Recording::new(420, 21);
        for trial in 0..21 {
            for sample in 0..1000 {
                curves.push(
                    (trial, 0),
                    curve_point((trial * 1000 + sample) as u32, trial, trial % 7),
                );
            }
        }
        assert_eq!(curves.captured(), 21_000);
        let plotted = report(curves.into_samples()).for_plot(0);
        assert_eq!(plotted.curves.len(), 420);
        assert!(plotted.curves.windows(2).all(|p| p[0].t_ms < p[1].t_ms));
        for trial in 0..21 {
            let group: Vec<_> = plotted.curves.iter().filter(|p| p.trial == trial).collect();
            assert_eq!(group.len(), 20);
            assert_eq!(group.first().unwrap().t_ms, trial as u32 * 1000);
            assert_eq!(group.last().unwrap().t_ms, trial as u32 * 1000 + 999);
        }
    }

    #[test]
    fn sorting_recorded_curves_does_not_mutate_the_live_report() {
        let report = report(vec![
            curve_point(0, 0, 3),
            curve_point(80, 0, 3),
            curve_point(20, 0, 3),
            curve_point(100, 0, 3),
        ]);
        let full = report.for_plot(0);
        assert_eq!(report.curves[1].t_ms, 80);
        assert_eq!(
            full.curves.iter().map(|p| p.t_ms).collect::<Vec<_>>(),
            [0, 20, 80, 100]
        );
        assert!(!Arc::ptr_eq(&report.curves, &full.curves));
    }

    #[test]
    fn summary_has_no_curves_and_preserves_counts_choices_and_completed_measurement() {
        let report = report((0..5).map(|i| curve_point(i * 20, 0, 3)).collect());
        let summary = report.summary();
        assert!(summary.curves.is_empty());
        assert_eq!(summary.sample_count, 5);
        assert_eq!(report.curves.len(), 5);
        let mut expected = serde_json::to_value(&report).unwrap();
        expected["curves"] = json!([]);
        assert_eq!(serde_json::to_value(&summary).unwrap(), expected);
        assert_eq!(summary.outcome, "unchanged");
        assert!(summary.recommended.is_none());
    }

    #[test]
    fn plot_decimation_preserves_real_samples_segment_endpoints_and_total_count() {
        assert!(report(Vec::new()).for_plot(1).curves.is_empty());
        let mut points = Vec::new();
        for (trial, axis, length) in [(5, 0, 5), (8, 1, 19), (8, 2, 2), (5, 0, 1)] {
            for _ in 0..length {
                points.push(curve_point(points.len() as u32 * 20, trial, axis));
            }
        }
        let report = report(points);
        for budget in [1, 6, 7, 8, 13, 26] {
            let plot = report.for_plot(budget);
            assert_eq!(plot.curves.len(), budget.max(7));
            assert_eq!(plot.sample_count, 27);
            assert!(
                plot.curves
                    .windows(2)
                    .all(|pair| pair[0].t_ms < pair[1].t_ms)
            );
            for point in plot.curves.iter() {
                let original = &report.curves[(point.t_ms / 20) as usize];
                assert_eq!(
                    serde_json::to_value(point).unwrap(),
                    serde_json::to_value(original).unwrap()
                );
            }
            for index in [0, 4, 5, 23, 24, 25, 26] {
                assert!(
                    plot.curves
                        .iter()
                        .any(|point| point.t_ms == report.curves[index].t_ms)
                );
            }
        }
    }
    #[test]
    fn plotted_long_records_preserve_passive_joint_jitter_peaks() {
        let mut points: Vec<_> = (0..2000).map(|i| curve_point(i * 20, 0, 3)).collect();
        for p in &mut points {
            p.feedback = p.reference;
            p.feedback_velocity = p.velocity;
        }
        points[139].feedback[6] += 0.03;
        points[823].feedback[6] -= 0.02;
        points[1537].feedback_velocity[1] += 0.4;
        for p in &mut points {
            p.effort = Some([0.0; 7]);
            p.driver_temperature = Some([35.0; 7]);
            p.winding_temperature = Some([50.0; 7]);
        }
        points[127].effort.as_mut().unwrap()[5] = -2.0;
        points[794].winding_temperature.as_mut().unwrap()[5] = 100.0;
        points[1543].driver_temperature.as_mut().unwrap()[6] = 55.0;
        let plotted = report(points).for_plot(200);
        for index in [139, 823, 1537, 127, 794, 1543] {
            assert!(
                plotted.curves.iter().any(|p| p.t_ms == index * 20),
                "passive joint peak {index} disappeared from the plot"
            );
        }
    }

    #[test]
    fn legacy_plot_budget_still_preserves_passive_joint_peaks_in_separate_buckets() {
        let mut points: Vec<_> = (0..101).map(|i| curve_point(i * 20, 0, 0)).collect();
        points[3].feedback[6] += 0.5;
        points[60].feedback[6] += 0.4;
        let plot = report(points).for_plot(58);
        for ms in [60, 1200] {
            assert!(plot.curves.iter().any(|p| p.t_ms == ms));
        }
    }

    #[test]
    fn fault_plot_keeps_every_retained_sample_in_the_last_five_seconds() {
        let mut run = report((0..2000).map(|i| curve_point(i * 20, 0, 5)).collect());
        run.fault = Some(MotorFault {
            axis: 5,
            code: 512,
            message: "J6 电机绕组过热".into(),
            t_ms: 40_000,
            driver_temperature: 48.0,
            winding_temperature: 105.0,
            position: 0.1,
            command: None,
            feedforward_effort: None,
            effort: -0.9,
            voltage: 24.0,
        });
        let plotted = run.for_plot(300);
        assert_eq!(plotted.curves.len(), 300);
        assert_eq!(plotted.curves[0].t_ms, 0);
        assert_eq!(
            plotted.curves[50..]
                .iter()
                .map(|p| p.t_ms)
                .collect::<Vec<_>>(),
            (35_000..40_000).step_by(20).collect::<Vec<_>>()
        );
        assert_eq!(plotted.fault.as_ref().unwrap().t_ms, 40_000);
        assert_eq!(run.for_plot(20).curves.len(), 20);
    }

    #[test]
    fn legacy_json_without_new_fields_and_with_numeric_axis_still_loads() {
        let tuning = ServoTuning::default();
        let legacy = json!({
            "id": "legacy-calibration", "request_id": "legacy-request",
            "created_at_ms": 1_795_305_600_000_i64, "side": "left", "port": "offline-test",
            "settings": { "axis": 3, "excursion": 0.1, "speed": 0.02, "max_friction": 0.2 },
            "center_reference": ([0.0; 7]), "center_measured": ([0.1; 7]), "tcp": null,
            "baseline": tuning, "recommended": null,
            "trials": [{ "index": 0, "phase": "baseline", "config": tuning, "metrics": {
                "windows": 1, "velocity_rms": 0.004, "tracking_rms": 0.005,
                "tracking_peak": 0.01, "other_peak": 0.002, "valid_ms": 100
            }}],
            "outcome": "unchanged", "improvement": null, "message": "测量完成"
        });
        let decoded: Report = serde_json::from_value(legacy).unwrap();
        assert_eq!(decoded.settings.axis, Some(3));
        assert!(!decoded.settings.auto_optimize);
        let metrics = decoded.trials[0].metrics.as_ref().unwrap();
        assert!(metrics.tracking_repeatability.is_none());
        assert!(
            serde_json::to_value(metrics)
                .unwrap()
                .get("tracking_repeatability")
                .is_none()
        );
        assert!(
            decoded.trials[0]
                .metrics
                .as_ref()
                .unwrap()
                .smoothness
                .is_none()
        );
        assert_eq!(decoded.trials[0].axis, None);
        assert!(decoded.choices.is_empty());
        assert_eq!(decoded.sample_count, 0);
        assert!(decoded.curves.is_empty());
        assert_eq!(decoded.for_plot(1).outcome, "unchanged");
    }

    #[test]
    fn full_reports_round_trip_with_raw_points_choices_and_after_trials() {
        let mut report = report(vec![curve_point(0, 0, 3), curve_point(20, 2, 3)]);
        report.trials.push(Trial {
            index: 2,
            phase: "after".into(),
            ..trial(2, 0.003, 0.003)
        });
        let encoded = serde_json::to_value(&report).unwrap();
        let decoded: Report = serde_json::from_value(encoded.clone()).unwrap();
        assert_eq!(serde_json::to_value(decoded).unwrap(), encoded);
        assert_eq!(encoded["settings"]["axis"], json!(3));
        assert_eq!(encoded["curves"][0]["command"], Value::Null);
        assert_eq!(encoded["choices"][0]["after_index"], json!(2));
        let mut status = Status {
            space: "joint".into(),
            id: report.id.clone(),
            request_id: report.request_id.clone(),
            state: "completed".into(),
            stage: "done".into(),
            axis: 3,
            trial_index: 2,
            trial_count: 3,
            leg_index: 5,
            leg_count: 6,
            progress: 1.0,
            report: Some(report.summary()),
            live: None,
        };
        let encoded = serde_json::to_value(&status).unwrap();
        assert!(encoded.get("live").is_none());
        let decoded: Status = serde_json::from_value(encoded.clone()).unwrap();
        assert!(decoded.live.is_none());
        assert_eq!(serde_json::to_value(decoded).unwrap(), encoded);

        status.state = "running".into();
        status.stage = "candidate".into();
        status.report = None;
        status.live = Some(report.curves[1].clone());
        let encoded = serde_json::to_value(&status).unwrap();
        assert_eq!(
            encoded["live"],
            serde_json::to_value(&report.curves[1]).unwrap()
        );
        let decoded: Status = serde_json::from_value(encoded.clone()).unwrap();
        assert_eq!(serde_json::to_value(decoded).unwrap(), encoded);
    }
}
