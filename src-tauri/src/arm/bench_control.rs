//! Bench writes are ordered and admitted on the same worker as desktop writes.
//! The public client header never substitutes for an existing desktop lease.
use super::*;
use crate::bench::{Action, Command, Model, Status, TTL, Target};

pub(super) struct Request {
    client: String,
    command: Command,
    deadline: Instant,
    reply: oneshot::Sender<Result<u64, ApiError>>,
}

#[derive(Clone)]
pub(super) struct Observation {
    model: Option<Arc<Kinematics>>,
    status: Status,
    positions: Option<[f64; 7]>,
    feedback_at: Option<Instant>,
    hold_at: Option<Instant>,
    stationary: bool,
}

impl ArmHandle {
    pub(crate) fn bench_read(&self) -> Result<(Model, Option<[f64; 7]>, Status), ApiError> {
        let s = self.state.borrow();
        let model = Model {
            side: s.side.clone(),
            arm: s
                .bench
                .model
                .clone()
                .ok_or_else(|| ApiError::new("model_error", "缺少机械臂模型"))?,
            tool: s.tcp_transform.unwrap_or_else(Pose::identity),
            magnet: s.magnet,
        };
        let positions = s
            .bench
            .feedback_at
            .filter(|at| at.elapsed() <= Duration::from_millis(FEEDBACK_MS))
            .and(s.bench.positions);
        Ok((model, positions, s.bench.status.clone()))
    }

    pub(crate) async fn bench_submit(
        &self,
        client: String,
        command: Command,
    ) -> Result<(), ApiError> {
        if self.is_closing() {
            return Err(ApiError::new("closing", "应用正在关闭"));
        }
        let stop = matches!(command, Command::Stop);
        let (reply, rx) = oneshot::channel();
        let request = Request {
            client,
            command,
            deadline: Instant::now() + Duration::from_millis(300),
            reply,
        };
        // Keep stop and all earlier bench submissions in FIFO order.
        self.priority
            .try_send(Work::Bench(request))
            .map_err(|_| ApiError::new("queue_full", "请求队列已满"))?;
        let generation = rx
            .await
            .map_err(|_| ApiError::new("closing", "控制线程已结束"))??;
        if stop {
            tokio::time::timeout(Duration::from_secs(5), self.confirm_stop(generation))
                .await
                .map_err(|_| ApiError::new("timeout", "未确认七轴停止"))??;
        }
        Ok(())
    }

    async fn confirm_stop(&self, generation: u64) -> Result<(), ApiError> {
        let mut snapshots = self.subscribe();
        let mut hold = None;
        loop {
            {
                let s = snapshots.borrow_and_update();
                if let Some(e) = &s.error {
                    return Err(e.clone());
                }
                if s.generation != generation
                    || !s.enabled
                    || !matches!(s.phase, Phase::Ready | Phase::Stopping)
                {
                    return Err(ApiError::new("stale_context", "停止确认期间设备状态改变"));
                }
                if s.phase == Phase::Ready
                    && let Some(sent) = s.bench.hold_at
                {
                    let since = *hold.get_or_insert(sent);
                    if s.bench.stationary
                        && s.bench.feedback_at.is_some_and(|at| {
                            at > since && at.elapsed() <= Duration::from_millis(FEEDBACK_MS)
                        })
                    {
                        return Ok(());
                    }
                } else {
                    hold = None;
                }
            }
            snapshots
                .changed()
                .await
                .map_err(|_| ApiError::new("closing", "控制线程已结束"))?;
        }
    }
}

impl Core {
    pub(super) fn bench_work(
        &mut self,
        request: Request,
        now: Instant,
        publisher: &watch::Sender<Snapshot>,
    ) {
        let result = if now > request.deadline || request.reply.is_closed() {
            Err(ApiError::new("timeout", "请求已过期"))
        } else {
            self.apply_bench(request.client, request.command, now)
                .map(|_| self.generation)
        };
        if self.dirty {
            self.seq += 1;
            publisher.send_replace(self.snapshot(Instant::now()));
            self.dirty = false;
        }
        let _ = request.reply.send(result);
    }

    pub(super) fn apply_bench(
        &mut self,
        client: String,
        command: Command,
        now: Instant,
    ) -> Result<(), ApiError> {
        if self.close_requested {
            return Err(ApiError::new("closing", "应用正在关闭"));
        }
        let owned = self
            .lease
            .as_ref()
            .filter(|l| l.bench_client.as_ref() == Some(&client) && l.expires > now);
        if !matches!(command, Command::Control(Action::Acquire)) && owned.is_none() {
            return Err(ApiError::new("not_owner", "未持有控制权"));
        }
        match command {
            Command::Control(action) => {
                let action = match action {
                    Action::Acquire => "acquire",
                    Action::Renew => "renew",
                    Action::Release => "release",
                };
                self.control(
                    ControlRequest {
                        action: action.into(),
                        client_id: "bench".into(),
                        lease_id: owned.map(|l| l.secret.clone()),
                    },
                    now,
                )?;
                if let Some(lease) = &mut self.lease {
                    lease.bench_client = Some(client);
                    lease.expires = now + TTL;
                }
            }
            Command::Magnet(_) => {
                return Err(ApiError::new(
                    "desktop_tool",
                    "请在机械臂的设置 TCP 中标定磁心",
                ));
            }
            Command::Stop => {
                self.apply("", Operation::Stop, now, now)?;
            }
            Command::Move {
                id,
                target,
                duration_s,
            } => {
                if self.calibration.is_some() {
                    return Err(ApiError::new("motion_busy", "校准正在进行"));
                }
                match target {
                    Target::Joint(q) => self.begin_joint_target(
                        &id,
                        q,
                        self.motion_tuning.joint_speed,
                        MotionMode::BenchJoint { settled_send: None },
                        duration_s,
                        now,
                    )?,
                    Target::Tcp(goal) => self.begin_move_tcp(&id, goal, duration_s, now)?,
                }
                self.bench = Status {
                    id: Some(id.clone()),
                    moving: true,
                    error: None,
                };
                self.record(&id, "accepted", "bench_move", "动作已接受");
            }
        }
        Ok(())
    }

    pub(super) fn bench_stationary(&self) -> bool {
        self.feedback.iter().all(|o| {
            o.as_ref().is_some_and(|o| {
                o.value.dq.abs() <= 0.01
                    && o.value.error == 0
                    && !o.value.timeout
                    && o.value.mode == 1
            })
        })
    }

    fn stationary_send(&self) -> Option<crate::protocol::SentReference> {
        self.bus.as_ref()?.latest_reference().filter(|s| {
            s.epoch == self.reference_version
                && !s.fallback_hold
                && s.dq.iter().all(|dq| dq.abs() < 1e-12)
        })
    }

    pub(super) fn bench_joint_settled(&mut self, settled: Option<Instant>) -> bool {
        let Some(sent) = self.stationary_send() else {
            return false;
        };
        let motion = self.motion.as_mut().unwrap();
        if !(0..7).all(|i| (sent.q[i] - motion.target[i]).abs() <= 0.01) {
            self.reference = sent.q;
            motion.mode = MotionMode::BenchJoint { settled_send: None };
            return false;
        }
        let since = settled.unwrap_or(sent.completed_at);
        motion.mode = MotionMode::BenchJoint {
            settled_send: Some(since),
        };
        self.oldest_feedback().is_some_and(|at| at > since) && self.bench_stationary()
    }

    pub(super) fn bench_observation(&self, now: Instant) -> Observation {
        let mut status = self.bench.clone();
        status.moving |= matches!(
            self.phase,
            Phase::Moving | Phase::Stopping | Phase::Teaching
        );
        if let Some(e) = &self.error {
            status.error = Some(format!("{}: {}", e.code, e.message));
        }
        Observation {
            status,
            model: self.model.clone(),
            positions: self.measured(now).ok(),
            feedback_at: self.oldest_feedback(),
            hold_at: if self.phase == Phase::Ready
                && self
                    .lease
                    .as_ref()
                    .is_some_and(|l| l.bench_client.is_some())
            {
                self.stationary_send().map(|s| s.completed_at)
            } else {
                None
            },
            stationary: self.bench_stationary(),
        }
    }
}
