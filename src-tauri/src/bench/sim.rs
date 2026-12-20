use super::*;
use crate::trajectory::quintic_progress;
use std::net::Ipv4Addr;

pub fn run_simulator(port: u16) -> Result<(), String> {
    tokio::runtime::Runtime::new()
        .map_err(|e| e.to_string())?
        .block_on(async {
            let listener = tokio::net::TcpListener::bind((Ipv4Addr::LOCALHOST, port))
                .await
                .map_err(|e| e.to_string())?;
            let router = router()?;
            println!(
                "Bench simulator http://{}/v1/bench",
                listener.local_addr().map_err(|e| e.to_string())?
            );
            axum::serve(listener, router)
                .await
                .map_err(|e| e.to_string())
        })
}

pub(super) fn router() -> Result<Router, String> {
    let backend = Backend::Simulator(Arc::new(Mutex::new(Simulator::new()?)));
    Ok(Router::new().nest("/v1/bench", routes(backend)))
}

pub(super) struct Simulator {
    model: Model,
    positions: Joints,
    owner: Option<(String, Instant)>,
    status: Status,
    motion: Option<Motion>,
}

struct Motion {
    start: Joints,
    end: Joints,
    path: Option<TcpPosePath>,
    started: Instant,
    duration_s: f64,
}

impl Simulator {
    pub(super) fn new() -> Result<Self, String> {
        Ok(Self {
            model: Model {
                side: "right".into(),
                arm: Arc::new(Kinematics::load("right")?),
                tool: Pose::identity(),
            },
            positions: [0.; 7],
            owner: None,
            status: Status::default(),
            motion: None,
        })
    }

    // Sample by monotonic time, including on stop/release. A late poll must
    // never integrate past the lease deadline, even after a long idle period.
    fn advance(&mut self, now: Instant) {
        let Some((_, expires)) = self.owner else {
            return;
        };
        if let Some(m) = &self.motion {
            let t = now
                .min(expires)
                .saturating_duration_since(m.started)
                .as_secs_f64()
                / m.duration_s;
            let u = quintic_progress(t).clamp(0., 1.);
            let sample = match m.path {
                Some(path) if t < 1. => self.model.linear_sample(m.start, m.end, path, u),
                _ => Ok(lerp(m.start, m.end, u)),
            };
            match sample {
                Ok(q) => {
                    self.positions = q;
                    if t >= 1. {
                        self.motion = None;
                        self.status.moving = false;
                    }
                }
                Err(e) => self.cancel(&e.message),
            }
        }
        if now >= expires {
            self.cancel("lease_expired");
            self.owner = None;
        }
    }

    fn cancel(&mut self, reason: &str) {
        if self.motion.take().is_some() {
            self.status.moving = false;
            self.status.error = Some(reason.to_owned());
        }
    }

    pub(super) fn read(&mut self, now: Instant) -> (Model, Option<Joints>, Status) {
        self.advance(now);
        (
            self.model.clone(),
            Some(self.positions),
            self.status.clone(),
        )
    }

    pub(super) fn submit(
        &mut self,
        client: &str,
        command: Command,
        now: Instant,
    ) -> Result<(), ApiError> {
        self.advance(now);
        if matches!(command, Command::Control(Action::Acquire)) {
            if self.owner.is_some() {
                return Err(ApiError::new("owned", "控制权已被占用"));
            }
            self.owner = Some((client.into(), now + TTL));
            return Ok(());
        }
        if self.owner.as_ref().is_none_or(|(id, _)| id != client) {
            return Err(ApiError::new("not_owner", "未持有控制权"));
        }
        match command {
            Command::Control(Action::Acquire) => unreachable!(),
            Command::Control(Action::Renew) => self.owner = Some((client.into(), now + TTL)),
            Command::Control(Action::Release) => {
                self.cancel("released");
                self.owner = None;
            }
            Command::Stop => self.cancel("stopped"),
            Command::Move {
                id,
                target,
                duration_s,
            } => {
                if self.motion.is_some() {
                    return Err(ApiError::new("motion_busy", "当前动作尚未结束"));
                }
                let start = self.positions;
                let (end, path) = match target {
                    Target::Joint(q) => (q, None),
                    Target::Tcp(goal) => {
                        let path = self.model.path(start, goal)?;
                        (self.model.solve(start, path.goal)?, Some(path))
                    }
                };
                self.motion = Some(Motion {
                    start,
                    end,
                    path,
                    started: now,
                    duration_s,
                });
                self.status = Status {
                    id: Some(id),
                    moving: true,
                    error: None,
                };
            }
        }
        Ok(())
    }
}
