//! Offline R1-7A comparison routines. Joint vectors use the app's SDK URDF
//! convention (radians). Measured positions and device limits are supplied by
//! the caller when choosing a pose, amplitude and rate for a real trial.

use crate::trajectory::quintic_progress;
use std::array;
use std::f64::consts::TAU;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FixedPattern {
    Hold,
    SingleJoint,
    MultiJoint,
    Speedup,
}

#[derive(Clone, Copy, Debug)]
pub struct FixedCurve {
    pub pattern: FixedPattern,
    pub amplitude: f64,
    pub frequency_hz: f64,
    pub cycles: f64,
    pub hold_s: f64,
    pub rate_hz: f64,
    pub speedup: f64,
    /// Zero-based joint index. A multi-joint run also sets J2, J4 and J6.
    pub joint_index: usize,
}

#[derive(Clone, Copy, Debug)]
pub struct FixedSample {
    pub time_s: f64,
    pub q: [f64; 7],
    pub dq: [f64; 7],
    pub ddq: [f64; 7],
}

impl FixedCurve {
    /// Samples the reference curve and its two discrete derivatives on the
    /// official comparison grid. Grid length rounds to nearest, ties to even.
    /// `sample_limit` bounds the number of emitted samples.
    pub fn sample_grid(
        self,
        start_q: [f64; 7],
        sample_limit: usize,
    ) -> Result<Vec<FixedSample>, String> {
        let frequency = self.frequency_hz * self.speedup;
        if self.joint_index >= 7
            || !start_q.iter().all(|value| value.is_finite())
            || ![
                self.amplitude,
                self.cycles,
                self.hold_s,
                self.rate_hz,
                frequency,
            ]
            .iter()
            .all(|value| value.is_finite())
            || self.rate_hz <= 0.0
            || self.hold_s < 0.0
            || self.cycles < 0.0
        {
            return Err("invalid fixed-curve parameters".into());
        }
        let motion_s = if frequency > 0.0 {
            self.cycles / frequency
        } else {
            0.0
        };
        let motion_end = self.hold_s + motion_s;
        let last = ((motion_end + self.hold_s) * self.rate_hz).round_ties_even();
        if !(1.0..usize::MAX as f64).contains(&last) {
            return Err("fixed curve needs a representable grid of at least two samples".into());
        }
        let count = last as usize + 1;
        if count > sample_limit || !(last / self.rate_hz).is_finite() {
            return Err("fixed-curve sample grid exceeds the limit or time range".into());
        }
        let mut samples = Vec::new();
        samples
            .try_reserve_exact(count)
            .map_err(|_| "fixed-curve sample grid is too large")?;

        let mut phases = [None; 7];
        if self.pattern != FixedPattern::Hold {
            phases[self.joint_index] = Some(0.0);
        }
        if matches!(
            self.pattern,
            FixedPattern::MultiJoint | FixedPattern::Speedup
        ) {
            phases[1] = Some(TAU / 3.0);
            phases[3] = Some(0.0);
            phases[5] = Some(2.0 * TAU / 3.0);
        }

        for index in 0..count {
            let time_s = index as f64 / self.rate_hz;
            let mut q = start_q;
            if (self.hold_s..motion_end).contains(&time_s) {
                let elapsed = time_s - self.hold_s;
                let ramp_s = motion_s * 0.25;
                let envelope = quintic_progress(elapsed.min(motion_s - elapsed) / ramp_s);
                let angle = TAU * frequency * elapsed;
                for (joint, phase) in phases.iter().enumerate() {
                    if let Some(phase) = phase {
                        q[joint] += (self.amplitude * envelope) * (angle + phase).sin();
                    }
                }
            }
            samples.push(FixedSample {
                time_s,
                q,
                dq: [0.0; 7],
                ddq: [0.0; 7],
            });
        }

        for index in 0..count {
            samples[index].dq = grid_derivative(&samples, index, self.rate_hz, |s| s.q);
        }
        for index in 0..count {
            samples[index].ddq = grid_derivative(&samples, index, self.rate_hz, |s| s.dq);
        }
        if samples.iter().any(|sample| {
            !sample.time_s.is_finite()
                || sample
                    .q
                    .iter()
                    .chain(&sample.dq)
                    .chain(&sample.ddq)
                    .any(|value| !value.is_finite())
        }) {
            return Err("fixed-curve positions or derivatives are unrepresentable".into());
        }
        Ok(samples)
    }
}

fn grid_derivative(
    samples: &[FixedSample],
    index: usize,
    rate_hz: f64,
    value: impl Fn(&FixedSample) -> [f64; 7],
) -> [f64; 7] {
    let before = index.saturating_sub(1);
    let after = (index + 1).min(samples.len() - 1);
    let left = value(&samples[before]);
    let right = value(&samples[after]);
    let span = (after - before) as f64;
    array::from_fn(|j| ((right[j] - left[j]) / span) * rate_hz)
}

/// A missing or nonpositive wall-clock timestamp maps to zero in the
/// official comparison clock. Conversion to absolute float seconds precedes
/// differencing, preserving the upstream clock's precision.
pub fn recorded_sample_times(stamps_ns: &[Option<i64>]) -> Vec<f64> {
    stamps_ns
        .iter()
        .map(|stamp| stamp.unwrap_or_default().max(0) as f64 / 1e9)
        .collect()
}

/// Index zero is a filler. Missing stamps and gaps below half a fallback tick
/// use a full fallback tick. Passing a cap selects official long-gap handling.
pub fn replay_frame_intervals(
    times_s: &[f64],
    fallback_hz: f64,
    max_gap_s: Option<f64>,
) -> Result<Vec<f64>, String> {
    if !fallback_hz.is_finite()
        || times_s.iter().any(|time| !time.is_finite())
        || max_gap_s.is_some_and(|cap| !cap.is_finite() || cap < 0.0)
    {
        return Err("invalid replay clock parameters".into());
    }
    let tick = 1.0 / fallback_hz.max(1.0);
    let mut intervals = vec![tick; times_s.len()];
    for (interval, pair) in intervals.iter_mut().skip(1).zip(times_s.windows(2)) {
        let delta = pair[1] - pair[0];
        if pair[0] > 0.0 && pair[1] > 0.0 && delta >= tick * 0.5 {
            *interval = delta.min(max_gap_s.unwrap_or(f64::INFINITY));
        }
    }
    Ok(intervals)
}

#[derive(Clone, Copy, Debug)]
pub struct ReplayFrame {
    pub q: [f64; 7],
    pub gripper: f64,
    /// Equal IDs allow interpolation. A change marks a pause/resume boundary.
    pub segment_id: i64,
}

#[derive(Clone, Copy, Debug)]
pub struct ReplaySample {
    pub q: [f64; 7],
    pub gripper: f64,
    /// Gap in recorded timeline seconds, before applying playback speed.
    pub gap_s: f64,
    pub wall_gap_s: f64,
}

/// Resamples each segment on a fresh control grid. The recorded endpoint is
/// emitted exactly, with the remaining gap, even when it falls off that grid.
/// `sample_limit` bounds the number of emitted samples across all segments.
pub fn resample_replay(
    frames: &[ReplayFrame],
    intervals: &[f64],
    control_hz: f64,
    speed: f64,
    sample_limit: usize,
) -> Result<Vec<ReplaySample>, String> {
    if frames.len() != intervals.len()
        || !control_hz.is_finite()
        || !speed.is_finite()
        || intervals.iter().any(|gap| !gap.is_finite() || *gap < 0.0)
        || frames.iter().any(|frame| {
            !frame.gripper.is_finite() || frame.q.iter().any(|value| !value.is_finite())
        })
    {
        return Err("invalid replay resampling input".into());
    }

    let speed = speed.max(1e-6);
    let tick = (1.0 / control_hz.max(1.0)) * speed;
    if tick <= 0.0 {
        return Err("replay control tick is unrepresentable".into());
    }

    let Some(first) = frames.first() else {
        return Ok(Vec::new());
    };
    if sample_limit == 0 {
        return Err("replay control grid exceeds the sample limit".into());
    }
    let endpoint = |frame: &ReplayFrame, gap_s| ReplaySample {
        q: frame.q,
        gripper: frame.gripper,
        gap_s,
        wall_gap_s: gap_s / speed,
    };
    let mut samples = vec![endpoint(first, 0.0)];
    let mut segment_start = 0.0;
    for (pair, &duration) in frames.windows(2).zip(&intervals[1..]) {
        let [from, to] = [pair[0], pair[1]];
        let end = segment_start + duration;
        if !end.is_finite()
            || (duration > 0.0 && end == segment_start)
            || !(duration / speed).is_finite()
        {
            return Err("replay duration is unrepresentable".into());
        }
        let remaining = sample_limit - samples.len();
        if remaining == 0 {
            return Err("replay control grid exceeds the sample limit".into());
        }
        if from.segment_id != to.segment_id {
            samples.push(endpoint(&to, duration));
            segment_start = end;
            continue;
        }

        let maximum_ticks = (duration / tick).ceil() as usize;
        samples
            .try_reserve(maximum_ticks.max(1).min(remaining))
            .map_err(|_| "replay control grid is too large")?;

        // The pinned replay script performs both calculations in accumulated
        // timeline units. Preserve that rounding at half-tick boundaries.
        let mut last_offset = 0.0;
        for step in 1..=maximum_ticks.min(remaining) {
            let offset = step as f64 * tick;
            if segment_start + offset >= end - 0.5 * tick {
                break;
            }
            if step == remaining {
                return Err("replay control grid exceeds the sample limit".into());
            }
            let fraction = offset / duration;
            let blend = |a, b| a + (b - a) * fraction;
            let q = array::from_fn(|joint| blend(from.q[joint], to.q[joint]));
            let gripper = blend(from.gripper, to.gripper);
            if !gripper.is_finite() || q.iter().any(|joint: &f64| !joint.is_finite()) {
                return Err("interpolated replay pose is unrepresentable".into());
            }
            samples.push(ReplaySample {
                q,
                gripper,
                gap_s: tick,
                wall_gap_s: tick / speed,
            });
            last_offset = offset;
        }
        samples.push(endpoint(&to, end - (segment_start + last_offset)));
        segment_start = end;
    }
    Ok(samples)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde::Deserialize;

    const FIXED: &str = include_str!("../tests/fixtures/unitree-fixed-curve.json");
    const REPLAY: &str = include_str!("../tests/fixtures/unitree-replay-clock.json");
    const WIRE: &str = include_str!("../tests/fixtures/unitree-sdk-motion-wire.json");
    const SDK_GOLDEN: &str = include_str!("../../resources/calibration/protocol-golden.json");

    type FixedSample = (f64, [f64; 7], [f64; 7], [f64; 7]);

    #[derive(Deserialize)]
    struct FixedCase {
        name: String,
        level: usize,
        model_start: [f64; 7],
        sdk_start: [f64; 7],
        params: FixedParams,
        samples: Vec<FixedSample>,
    }

    #[derive(Deserialize)]
    struct FixedParams {
        amplitude: f64,
        frequency: f64,
        cycles: f64,
        hold_s: f64,
        rate: f64,
        speedup: f64,
        joint_idx: usize,
    }

    fn close(actual: f64, expected: f64, absolute: f64, label: impl std::fmt::Display) -> f64 {
        let error = (actual - expected).abs();
        let tolerance = absolute + 1e-10 * expected.abs();
        assert!(
            error <= tolerance,
            "{label}: {actual:.17} vs {expected:.17}, error {error:e}, tolerance {tolerance:e}"
        );
        error
    }

    #[test]
    fn fixed_curves_match_pinned_q_dq_ddq_at_every_sample() {
        let cases: Vec<FixedCase> = serde_json::from_str(FIXED).unwrap();
        for case in cases {
            let pattern = [
                FixedPattern::Hold,
                FixedPattern::SingleJoint,
                FixedPattern::MultiJoint,
                FixedPattern::Speedup,
            ][case.level];
            let p = case.params;
            let curve = FixedCurve {
                pattern,
                amplitude: p.amplitude,
                frequency_hz: p.frequency,
                cycles: p.cycles,
                hold_s: p.hold_s,
                rate_hz: p.rate,
                speedup: p.speedup,
                joint_index: p.joint_idx,
            };
            // The pinned simulator uses the opposite J4 sign. The application's
            // planning convention is already the SDK URDF convention.
            let mut start_q = case.model_start;
            start_q[3] = -start_q[3];
            assert_eq!(start_q, case.sdk_start);
            let actual = curve.sample_grid(start_q, case.samples.len()).unwrap();
            assert_eq!(actual.len(), case.samples.len(), "{}", case.name);
            if case.name == "speedup_grid_ends_during_motion" {
                let &(last_t, last_q, _, _) = case.samples.last().unwrap();
                assert_eq!(last_t, 0.46);
                assert!(last_t < p.cycles / (p.frequency * p.speedup));
                assert!((last_q[3] - start_q[3]).abs() > 1e-4);
            }
            let mut maxima = [0.0_f64; 4];
            for (step, (actual, expected)) in actual.iter().zip(case.samples).enumerate() {
                let (t, q, dq, ddq) = expected;
                let name = &case.name;
                maxima[0] = maxima[0].max(close(
                    actual.time_s,
                    t,
                    1e-14,
                    format_args!("{name} sample {step}, time"),
                ));
                for (component, (actual, expected, tolerance)) in [
                    (actual.q, q, 1e-13),
                    (actual.dq, dq, 1e-11),
                    (actual.ddq, ddq, 1e-9),
                ]
                .into_iter()
                .enumerate()
                {
                    for joint in 0..7 {
                        let error = close(
                            actual[joint],
                            expected[joint],
                            tolerance,
                            format_args!(
                                "{name} sample {step}, derivative {component}, J{}",
                                joint + 1
                            ),
                        );
                        maxima[component + 1] = maxima[component + 1].max(error);
                    }
                }
            }
            println!(
                "{}: {} samples, max |Δ(t, q, dq, ddq)| = {maxima:?}",
                case.name,
                actual.len()
            );
            assert_eq!(actual.first().unwrap().q, start_q);
        }
    }

    #[derive(Deserialize)]
    struct ReplayCase {
        name: String,
        fallback_hz: f64,
        max_gap_s: f64,
        control_hz: f64,
        speed: f64,
        frames: Vec<RecordedFrame>,
        q: Vec<[f64; 7]>,
        gripper: Vec<f64>,
        source_times_s: Vec<f64>,
        source_gaps_s: Vec<f64>,
        samples: Vec<(f64, f64, [f64; 7], f64)>,
    }

    #[derive(Deserialize)]
    struct RecordedFrame {
        sample_time_ns: Option<i64>,
        record_segment: i64,
    }

    #[test]
    fn replay_clock_matches_pinned_intervals_poses_and_segment_endpoints() {
        let cases: Vec<ReplayCase> = serde_json::from_str(REPLAY).unwrap();
        for case in cases {
            let stamps = (0..case.q.len())
                .map(|i| case.frames.get(i).and_then(|frame| frame.sample_time_ns))
                .collect::<Vec<_>>();
            let source_times = recorded_sample_times(&stamps);
            assert_eq!(
                source_times, case.source_times_s,
                "{} timestamp conversion",
                case.name
            );
            let intervals =
                replay_frame_intervals(&source_times, case.fallback_hz, Some(case.max_gap_s))
                    .unwrap();
            assert_eq!(intervals, case.source_gaps_s, "{} source gaps", case.name);
            let frames = case
                .q
                .into_iter()
                .zip(case.gripper)
                .enumerate()
                .map(|(i, (q, gripper))| ReplayFrame {
                    q,
                    gripper,
                    segment_id: case.frames.get(i).map_or(0, |f| f.record_segment),
                })
                .collect::<Vec<_>>();
            let actual = resample_replay(
                &frames,
                &intervals,
                case.control_hz,
                case.speed,
                case.samples.len(),
            )
            .unwrap();
            assert_eq!(actual.len(), case.samples.len(), "{}", case.name);

            let mut maxima = [0.0_f64; 4];
            for (i, (actual, expected)) in actual.iter().zip(&case.samples).enumerate() {
                let (gap, wall_gap, q, gripper) = *expected;
                let name = &case.name;
                for (index, (actual, expected, label)) in [
                    (actual.gap_s, gap, "source gap"),
                    (actual.wall_gap_s, wall_gap, "wall gap"),
                    (actual.gripper, gripper, "gripper"),
                ]
                .into_iter()
                .enumerate()
                {
                    maxima[index] = maxima[index].max(close(
                        actual,
                        expected,
                        1e-13,
                        format_args!("{name} sample {i} {label}"),
                    ));
                }
                for (joint, expected) in q.into_iter().enumerate() {
                    maxima[3] = maxima[3].max(close(
                        actual.q[joint],
                        expected,
                        1e-13,
                        format_args!("{name} sample {i}, J{}", joint + 1),
                    ));
                }
            }

            // Every recorded pose must occur exactly in order, even across a
            // pause/resume splice or two source frames with the same pose.
            let mut output = actual.iter();
            for (i, frame) in frames.iter().enumerate() {
                assert!(
                    output.any(|point| point.q == frame.q && point.gripper == frame.gripper),
                    "{} missing exact endpoint {i}",
                    case.name
                );
            }
            let source_duration: f64 = intervals.iter().skip(1).sum();
            let sampled_duration: f64 = actual.iter().map(|sample| sample.wall_gap_s).sum();
            close(
                sampled_duration,
                source_duration / case.speed,
                1e-13,
                &case.name,
            );
            println!(
                "{}: {} source frames, {} output samples, {sampled_duration:.12}s wall, max errors {maxima:?}",
                case.name,
                frames.len(),
                actual.len()
            );
        }
    }

    #[test]
    fn uncapped_comparison_keeps_the_recorded_pause() {
        let stamps = recorded_sample_times(&[Some(1_000_000_000), Some(2_200_000_000)]);
        let capped = replay_frame_intervals(&stamps, 50.0, Some(0.19)).unwrap();
        let uncapped = replay_frame_intervals(&stamps, 50.0, None).unwrap();
        assert_eq!(capped, [0.02, 0.19]);
        close(uncapped[1], 1.2, 1e-14, "uncapped pause");
    }

    #[test]
    fn comparison_grids_reject_unrepresentable_or_over_budget_output() {
        let curve = FixedCurve {
            pattern: FixedPattern::Hold,
            amplitude: 0.0,
            frequency_hz: 0.0,
            cycles: 0.0,
            hold_s: 1.0,
            rate_hz: 50.0,
            speedup: 1.0,
            joint_index: 0,
        };
        assert!(curve.sample_grid([0.0; 7], 100).is_err());
        let extreme = FixedCurve {
            hold_s: 7.5e307,
            rate_hz: 5e-309,
            ..curve
        };
        assert!(extreme.sample_grid([0.0; 7], 2).is_err());
        let frame = ReplayFrame {
            q: [0.0; 7],
            gripper: 0.0,
            segment_id: 0,
        };
        assert!(resample_replay(&[frame; 2], &[0.0, 60.0], 50.0, 1e-6, 20).is_err());
    }

    #[derive(Deserialize)]
    struct WireFixture {
        sdk_commit: String,
        source_curve: String,
        source_sample_index: usize,
        joints: Vec<WireJoint>,
        clamps: ClampCase,
    }

    #[derive(Deserialize)]
    struct WireJoint {
        side: String,
        id: u8,
        q: f64,
        dq: f64,
        tau: f64,
        kp: f64,
        kd: f64,
        command: String,
        feedback: String,
        decoded: [f64; 3],
    }

    #[derive(Deserialize)]
    struct ClampCase {
        tau_nm: f64,
        tau_command: String,
        kp: f64,
        kp_command: String,
        velocity_rad_s: f64,
        velocity_command: String,
    }

    fn wire_fixture() -> WireFixture {
        let fixture: WireFixture = serde_json::from_str(WIRE).unwrap();
        let original: serde_json::Value = serde_json::from_str(SDK_GOLDEN).unwrap();
        assert_eq!(fixture.sdk_commit, original["sdk_commit"].as_str().unwrap());
        fixture
    }

    #[test]
    fn both_sdk_calibrations_match_quantized_positions_and_velocities() {
        let fixture = wire_fixture();
        let curves: Vec<FixedCase> = serde_json::from_str(FIXED).unwrap();
        let curve = curves
            .iter()
            .find(|case| case.name == fixture.source_curve)
            .unwrap();
        let (_, input_q, input_dq, _) = curve.samples[fixture.source_sample_index];
        for side in ["left", "right"] {
            let joints: Vec<_> = fixture.joints.iter().filter(|j| j.side == side).collect();
            assert_eq!(joints.len(), 7);
            let q = array::from_fn(|i| joints[i].q);
            let dq = array::from_fn(|i| joints[i].dq);
            let (wire_q, wire_dq) = crate::protocol::test_wire_targets(side, q, dq);
            for (i, expected) in joints.iter().enumerate() {
                assert_eq!(expected.id as usize, i, "{side} joint order");
                assert_eq!(q[i], f64::from(input_q[i] as f32), "{side} SDK input q");
                assert_eq!(dq[i], f64::from(input_dq[i] as f32), "{side} SDK input dq");
                assert_eq!(wire_q[i], expected.decoded[0], "{side} J{} q", i + 1);
                assert_eq!(wire_dq[i], expected.decoded[1], "{side} J{} dq", i + 1);
            }
        }
    }

    #[test]
    fn both_sdk_calibrations_match_complete_packets_feedback_and_local_clamp_policy() {
        use crate::protocol::{DriveMode, Setpoint, test_sdk_fixture_bus};

        let decode_hex = |hex: &str| {
            let (pairs, remainder) = hex.as_bytes().as_chunks::<2>();
            assert!(remainder.is_empty());
            pairs
                .iter()
                .map(|pair| u8::from_str_radix(std::str::from_utf8(pair).unwrap(), 16).unwrap())
                .collect::<Vec<_>>()
        };
        let fixture = wire_fixture();
        for side in ["left", "right"] {
            let joints: Vec<_> = fixture.joints.iter().filter(|j| j.side == side).collect();
            let frames = joints
                .iter()
                .flat_map(|joint| decode_hex(&joint.feedback))
                .collect();
            let (mut bus, capture) = test_sdk_fixture_bus(side, frames);
            let setpoints: [Setpoint; 7] = array::from_fn(|i| {
                let j = joints[i];
                Setpoint {
                    mode: DriveMode::Servo,
                    q: j.q,
                    dq: j.dq,
                    tau: j.tau,
                    kp: j.kp,
                    kd: j.kd,
                }
            });

            if side == "right" {
                let outside_sdk_tau = decode_hex(&fixture.clamps.tau_command);
                let outside_sdk_kp = decode_hex(&fixture.clamps.kp_command);
                let outside_sdk_dq = decode_hex(&fixture.clamps.velocity_command);
                assert_eq!(
                    i16::from_le_bytes(outside_sdk_tau[4..6].try_into().unwrap()),
                    -12_971
                );
                assert_eq!(
                    i16::from_le_bytes(outside_sdk_kp[12..14].try_into().unwrap()),
                    0
                );
                assert_eq!(
                    i16::from_le_bytes(outside_sdk_dq[6..8].try_into().unwrap()),
                    i16::MAX
                );
                let mut invalid = setpoints;
                invalid[0].tau = fixture.clamps.tau_nm;
                assert!(
                    bus.write_all(&invalid).is_err(),
                    "app rejects out-of-range torque"
                );
                invalid = setpoints;
                invalid[1].kp = fixture.clamps.kp;
                assert!(
                    bus.write_all(&invalid).is_err(),
                    "app rejects out-of-range gain"
                );
                invalid = setpoints;
                invalid[2].dq = fixture.clamps.velocity_rad_s;
                assert!(
                    bus.write_all(&invalid).is_err(),
                    "app rejects out-of-range velocity"
                );
            }

            assert!(capture().is_empty(), "{side} sent part of an invalid batch");
            let feedback = bus.exchange_all(&setpoints).unwrap();
            let command_bytes = joints
                .iter()
                .flat_map(|joint| decode_hex(&joint.command))
                .collect::<Vec<_>>();
            assert_eq!(capture(), command_bytes, "{side} complete command batch");
            for (actual, expected) in feedback.into_iter().zip(joints) {
                let actual =
                    actual.unwrap_or_else(|| panic!("{side} missing feedback ID {}", expected.id));
                assert_eq!(actual.id, expected.id);
                assert_eq!(
                    [actual.q, actual.dq, actual.tau],
                    expected.decoded,
                    "{side} ID {} calibrated feedback",
                    expected.id
                );
                assert_eq!(actual.mode, 1);
                assert!(actual.timeout);
                assert_eq!(
                    [
                        actual.temperature,
                        actual.winding_temperature,
                        actual.voltage
                    ],
                    [31.0, 42.0, 48.5]
                );
            }
        }
    }
}
