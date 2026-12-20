//! Shared HTTP contract. Only the authenticated desktop router can construct
//! the hardware backend. The headless executable never starts Tauri or a bus.
mod models;
mod sim;
#[cfg(test)]
mod tests;

use crate::{
    arm::{ApiError, ArmHandle},
    kinematics::{Kinematics, Magnet, Pose, TcpPosePath},
};
use axum::{
    Json, Router,
    extract::{State, rejection::JsonRejection},
    http::{HeaderMap, StatusCode},
    response::{IntoResponse, Response},
    routing::{get, post},
};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::{
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

pub use sim::run_simulator;
pub(crate) const TTL: Duration = Duration::from_secs(5);
type Joints = [f64; 7];

#[derive(Clone, Copy, Deserialize)]
#[serde(rename_all = "lowercase")]
pub(crate) enum Action {
    Acquire,
    Renew,
    Release,
}

#[derive(Clone, Copy)]
pub(crate) enum Target {
    Joint(Joints),
    Tcp(Pose),
}

pub(crate) enum Command {
    Control(Action),
    Magnet(sim::Tool),
    Move {
        id: String,
        target: Target,
        duration_s: f64,
    },
    Stop,
}

#[derive(Clone, Copy, Deserialize)]
#[serde(rename_all = "lowercase")]
enum Mode {
    Joint,
    Linear,
}

#[derive(Deserialize)]
struct Preview {
    positions: Option<Joints>,
    tcp: Option<Pose>,
    from: Option<Joints>,
    fraction: Option<f64>,
    mode: Option<Mode>,
}

#[derive(Deserialize)]
struct Move {
    positions: Option<Joints>,
    tcp: Option<Pose>,
    duration_s: f64,
}

fn target(positions: Option<Joints>, tcp: Option<Pose>) -> Result<Target, ApiError> {
    match (positions, tcp) {
        (Some(q), None) => Ok(Target::Joint(q)),
        (None, Some(pose)) => Ok(Target::Tcp(pose)),
        _ => Err(ApiError::new(
            "invalid_target",
            "请只提供 positions 或 tcp 之一",
        )),
    }
}

#[derive(Serialize)]
struct Geometry {
    positions: Joints,
    tcp: Pose,
    links: [[f64; 3]; 9],
    tcp_transform: Pose,
    magnet: Option<Magnet>,
}

#[derive(Default, Clone, Serialize)]
pub(crate) struct Status {
    pub id: Option<String>,
    pub moving: bool,
    pub error: Option<String>,
}

#[derive(Serialize)]
struct BenchState {
    #[serde(flatten)]
    geometry: Geometry,
    #[serde(flatten)]
    status: Status,
    side: String,
    simulation: bool,
    source: &'static str,
}

#[derive(Clone)]
pub(crate) struct Model {
    pub side: String,
    pub arm: Arc<Kinematics>,
    pub tool: Pose,
    pub magnet: Option<Magnet>,
}

fn geometry_error(message: String) -> ApiError {
    ApiError::new("kinematics", message)
}

fn lerp(start: Joints, end: Joints, t: f64) -> Joints {
    std::array::from_fn(|i| (1. - t) * start[i] + t * end[i])
}

impl Model {
    fn geometry(&self, positions: Joints) -> Result<Geometry, ApiError> {
        let (tcp, links) = self
            .arm
            .fk_links(&positions, &self.tool)
            .map_err(geometry_error)?;
        Ok(Geometry {
            positions,
            tcp,
            links,
            tcp_transform: self.tool,
            magnet: self.magnet,
        })
    }

    fn path(&self, start: Joints, goal: Pose) -> Result<TcpPosePath, ApiError> {
        let initial = self.arm.fk(&start, &self.tool).map_err(geometry_error)?;
        TcpPosePath::new(initial, goal, self.arm.reach_radius(&self.tool)).map_err(geometry_error)
    }

    fn solve(&self, seed: Joints, goal: Pose) -> Result<Joints, ApiError> {
        self.inverse(seed, seed, goal, false)
    }

    fn linear_sample(
        &self,
        start: Joints,
        end: Joints,
        path: TcpPosePath,
        t: f64,
    ) -> Result<Joints, ApiError> {
        let goal = path.pose(t).map_err(geometry_error)?;
        self.inverse(start, lerp(start, end, t), goal, true)
    }

    fn inverse(
        &self,
        origin: Joints,
        seed: Joints,
        goal: Pose,
        interior: bool,
    ) -> Result<Joints, ApiError> {
        let bounds = self
            .arm
            .continuation_bounds(&origin)
            .map_err(geometry_error)?;
        // Keep every sample inside the same travel envelope as TcpMoveGuard.
        let seed = std::array::from_fn(|i| seed[i].clamp(bounds.lower[i], bounds.upper[i]));
        // Prefer the nearby redundant solution before admitting a wide joint excursion.
        let solve = |radius| {
            self.arm.continue_pose_with_residual(
                &seed,
                &self.tool,
                &goal,
                radius,
                bounds,
                |actual| interior && TcpPosePath::reference_matches(&goal, actual),
            )
        };
        solve(0.25)
            .or_else(|_| solve(std::f64::consts::PI))
            .map_err(|e| ApiError::new("tcp_unreachable", e))
    }

    fn preview(&self, request: Preview, current: Option<Joints>) -> Result<Geometry, ApiError> {
        let target = target(request.positions, request.tcp)?;
        let q = match (target, request.from, request.fraction, request.mode) {
            (Target::Joint(q), None, None, None) => q,
            (Target::Tcp(goal), None, None, None) => {
                let seed = current.ok_or_else(no_feedback)?;
                self.solve(seed, self.path(seed, goal)?.goal)?
            }
            (Target::Joint(end), Some(start), Some(t), Some(mode)) if (0.0..=1.0).contains(&t) => {
                let seed = lerp(start, end, t);
                if matches!(mode, Mode::Linear) && t > 0. && t < 1. {
                    let goal = self.arm.fk(&end, &self.tool).map_err(geometry_error)?;
                    self.linear_sample(start, end, self.path(start, goal)?, t)?
                } else {
                    seed
                }
            }
            _ => {
                return Err(ApiError::new(
                    "invalid_segment",
                    "分段预览需要 positions、from、fraction (0..1) 和 mode",
                ));
            }
        };
        self.geometry(q)
    }
}

fn no_feedback() -> ApiError {
    ApiError::new("feedback_missing", "需要新鲜的七轴反馈")
}

#[derive(Clone)]
enum Backend {
    Hardware(ArmHandle),
    Simulator(Arc<Mutex<sim::Simulator>>),
}

impl Backend {
    fn read(&self) -> Result<(Model, Option<Joints>, Status), ApiError> {
        match self {
            Self::Hardware(arm) => arm.bench_read(),
            Self::Simulator(sim) => Ok(sim.lock().unwrap().read(Instant::now())),
        }
    }
    async fn submit(&self, headers: HeaderMap, command: Command) -> Result<(), ApiError> {
        let mut values = headers.get_all("x-bench-client").iter();
        let client = values
            .next()
            .and_then(|v| v.to_str().ok())
            .map(str::trim)
            .filter(|v| !v.is_empty() && values.next().is_none())
            .ok_or_else(|| ApiError::new("invalid_client", "需要唯一的 X-Bench-Client"))?;
        match self {
            Self::Hardware(arm) => arm.bench_submit(client.to_owned(), command).await,
            Self::Simulator(sim) => sim.lock().unwrap().submit(client, command, Instant::now()),
        }
    }
}

fn routes(backend: Backend) -> Router {
    Router::new()
        .merge(models::routes())
        .route("/state", get(state))
        .route("/preview", post(preview))
        .route("/magnet", post(configure_magnet))
        .route("/control", post(control))
        .route("/move", post(start_move))
        .route("/stop", post(stop))
        .fallback(async || {
            (
                StatusCode::NOT_FOUND,
                Json(json!({"code":"not_found","message":"Unknown bench route"})),
            )
        })
        .method_not_allowed_fallback(async || {
            (
                StatusCode::METHOD_NOT_ALLOWED,
                Json(json!({"code":"method_not_allowed","message":"Unsupported method"})),
            )
        })
        .with_state(backend)
}

pub(crate) fn hardware(arm: ArmHandle) -> Router {
    routes(Backend::Hardware(arm))
}

fn body<T>(request: Result<Json<T>, JsonRejection>) -> Result<T, ApiError> {
    request
        .map(|Json(value)| value)
        .map_err(|e| ApiError::new("invalid_json", e.body_text()))
}

async fn state(State(backend): State<Backend>) -> Result<Response, ApiError> {
    let simulation = matches!(backend, Backend::Simulator(_));
    let (model, current, status) = backend.read()?;
    let Some(current) = current else {
        // A lost connection must not publish stale positions as measured.
        let error = no_feedback();
        return Ok((
            StatusCode::SERVICE_UNAVAILABLE,
            Json(json!({
                "code":error.code, "message":error.message, "id":status.id, "side":model.side,
                "moving":status.moving, "error":status.error.unwrap_or(error.message)
            })),
        )
            .into_response());
    };
    Ok(Json(BenchState {
        geometry: model.geometry(current)?,
        side: model.side,
        status,
        simulation,
        source: if simulation { "simulator" } else { "feedback" },
    })
    .into_response())
}

async fn configure_magnet(
    State(backend): State<Backend>,
    headers: HeaderMap,
    request: Result<Json<sim::Tool>, JsonRejection>,
) -> Result<Json<Value>, ApiError> {
    backend
        .submit(headers, Command::Magnet(body(request)?))
        .await?;
    Ok(Json(json!({})))
}

async fn preview(
    State(backend): State<Backend>,
    request: Result<Json<Preview>, JsonRejection>,
) -> Result<Json<Geometry>, ApiError> {
    let request = body(request)?;
    let (model, current, _) = backend.read()?;
    tokio::task::spawn_blocking(move || model.preview(request, current))
        .await
        .map_err(|_| ApiError::new("preview_failed", "预览任务失败"))?
        .map(Json)
}

#[derive(Deserialize)]
struct Control {
    action: Action,
}

async fn control(
    State(backend): State<Backend>,
    headers: HeaderMap,
    request: Result<Json<Control>, JsonRejection>,
) -> Result<Json<Value>, ApiError> {
    backend
        .submit(headers, Command::Control(body(request)?.action))
        .await?;
    Ok(Json(json!({})))
}

async fn start_move(
    State(backend): State<Backend>,
    headers: HeaderMap,
    request: Result<Json<Move>, JsonRejection>,
) -> Result<Json<Value>, ApiError> {
    let Move {
        positions,
        tcp,
        duration_s,
    } = body(request)?;
    if !duration_s.is_finite() || duration_s <= 0. {
        return Err(ApiError::new(
            "invalid_duration",
            "duration_s 必须为有限正数",
        ));
    }
    let id = uuid::Uuid::new_v4().to_string();
    backend
        .submit(
            headers,
            Command::Move {
                id: id.clone(),
                target: target(positions, tcp)?,
                duration_s,
            },
        )
        .await?;
    Ok(Json(json!({"id":id})))
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Empty {}

async fn stop(
    State(backend): State<Backend>,
    headers: HeaderMap,
    request: Result<Json<Empty>, JsonRejection>,
) -> Result<Json<Value>, ApiError> {
    body(request)?;
    backend.submit(headers, Command::Stop).await?;
    Ok(Json(json!({})))
}
