use super::*;
use crate::{
    arm::{CommandRequest, ControlRequest, Operation, Phase},
    journal::Journal,
    kinematics::pose_error,
    server,
};
use reqwest::Client;

#[test]
fn expiry_freezes_motion_even_without_polling() {
    let mut sim = sim::Simulator::new().unwrap();
    let t = Instant::now();
    sim.submit("a", Command::Control(Action::Acquire), t)
        .unwrap();
    sim.submit(
        "a",
        Command::Move {
            id: "m".into(),
            target: Target::Joint([1.; 7]),
            duration_s: 14.,
        },
        t,
    )
    .unwrap();
    sim.submit(
        "a",
        Command::Control(Action::Renew),
        t + Duration::from_secs(2),
    )
    .unwrap();
    let late = t + Duration::from_secs(20);
    let (_, q, status) = sim.read(late);
    assert_eq!(q, Some([0.5; 7]));
    assert!(!status.moving);
    assert_eq!(status.id.as_deref(), Some("m"));
    assert_eq!(status.error.as_deref(), Some("lease_expired"));
    assert!(
        sim.submit("a", Command::Control(Action::Renew), late)
            .is_err()
    );
    sim.submit("b", Command::Control(Action::Acquire), late)
        .unwrap();
}

async fn request(req: reqwest::RequestBuilder, expected: StatusCode) -> Value {
    let response = req.send().await.unwrap();
    let status = response.status();
    let body = response.json::<Value>().await.unwrap();
    assert_eq!(status, expected, "{body}");
    if !expected.is_success() {
        assert!(body["message"].is_string(), "{body}");
    }
    body
}

#[tokio::test]
async fn simulator_magnet_changes_fk_and_survives_restart() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("tool.json");
    let client = Client::new();
    let magnet = json!({"diameter_m":0.04,"length_m":0.024,"axis_tcp":[0.,-1.,0.]});
    let offset = json!([0., -0.059736, 0.]);
    for first_run in [true, false] {
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let base = format!("http://{}/v1/bench", listener.local_addr().unwrap());
        let app = sim::router(Some(path.clone())).unwrap();
        let task = tokio::spawn(async move { axum::serve(listener, app).await.unwrap() });
        let get = || request(client.get(format!("{base}/state")), StatusCode::OK);
        if first_run {
            let initial = get().await;
            let write = |route: &str, body: Value| {
                client
                    .post(format!("{base}/{route}"))
                    .header("X-Bench-Client", "test")
                    .json(&body)
            };
            request(
                write("control", json!({"action":"acquire"})),
                StatusCode::OK,
            )
            .await;
            request(
                write("magnet", json!({"center_link7_m":offset,"magnet":magnet})),
                StatusCode::OK,
            )
            .await;
            let changed = get().await;
            assert_eq!(changed["positions"], initial["positions"]);
            assert_ne!(changed["tcp"], initial["tcp"]);
        }
        let state = get().await;
        assert_eq!(state["magnet"], magnet);
        assert_eq!(state["tcp_transform"]["translation"], offset);
        let preview = request(
            client
                .post(format!("{base}/preview"))
                .json(&json!({"positions":state["positions"]})),
            StatusCode::OK,
        )
        .await;
        assert_eq!(preview["tcp"], state["tcp"]);
        assert_eq!(preview["magnet"], magnet);
        task.abort();
    }
}

#[tokio::test]
async fn simulator_http_motion_lease_preview_and_stop() {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let base = format!("http://{}/v1/bench", listener.local_addr().unwrap());
    let task = tokio::spawn(async move {
        axum::serve(listener, sim::router(None).unwrap())
            .await
            .unwrap()
    });
    let client = Client::new();
    let post = |path: &str, body: Value| client.post(format!("{base}/{path}")).json(&body);
    let write = |path: &str, body: Value| post(path, body).header("X-Bench-Client", "a");
    let get = || request(client.get(format!("{base}/state")), StatusCode::OK);
    let preview = |body| request(post("preview", body), StatusCode::OK);
    let start = get().await;
    assert_eq!(start["simulation"], true);
    assert_eq!(start["side"], "right");
    verify_models(&client, &base, false).await;
    assert_eq!(start["moving"], false);
    assert_eq!(start["links"].as_array().unwrap().len(), 9);
    assert_eq!(start["links"][0], json!([0., 0., 0.]));
    assert_eq!(start["links"][8], start["tcp"]["translation"]);
    let end = [0.1, 0.1, 0., 0.1, 0., 0., 0.];
    let goal = preview(json!({"positions":end})).await;
    let ik = preview(json!({"tcp":goal["tcp"]})).await;
    let q: Joints = serde_json::from_value(ik["positions"].clone()).unwrap();
    assert!(q.iter().all(|v| v.abs() <= 0.25), "{q:?}");
    let pose = |v: &Value| serde_json::from_value::<Pose>(v["tcp"].clone()).unwrap();
    let same = |a: Pose, b: Pose| assert!(pose_error(&a, &b).iter().all(|v| v.abs() < 1e-8));
    same(pose(&goal), pose(&ik));
    let segment = |mode: &str, t: f64| json!({"positions":end,"from":start["positions"],"mode":mode,"fraction":t});
    let mid = preview(segment("joint", 0.5)).await;
    assert_eq!(mid["positions"], json!(end.map(|q| q * 0.5)));
    let linear = preview(segment("linear", 0.5)).await;
    let path = TcpPosePath::new(pose(&start), pose(&goal), 1.).unwrap();
    same(pose(&linear), path.pose(0.5).unwrap());
    assert_ne!(mid["tcp"], linear["tcp"]);
    assert_eq!(preview(segment("linear", 1.)).await, goal);
    assert_eq!(get().await, start);
    for invalid in [
        json!({}),
        json!({"positions":[1,2]}),
        segment("linear", 1.1),
        segment("other", 0.2),
        json!({"positions":end,"tcp":goal["tcp"]}),
        json!({"tcp":{"translation":[10,0,0],"rotation":[0,0,0,1]}}),
    ] {
        request(post("preview", invalid), StatusCode::BAD_REQUEST).await;
    }
    let acquire = json!({"action":"acquire"});
    request(post("control", acquire.clone()), StatusCode::BAD_REQUEST).await;
    request(write("stop", json!({})), StatusCode::CONFLICT).await;
    assert_eq!(
        request(write("control", acquire.clone()), StatusCode::OK).await,
        json!({})
    );
    request(
        post("control", acquire).header("X-Bench-Client", "b"),
        StatusCode::CONFLICT,
    )
    .await;
    request(
        post("stop", json!({})).header("X-Bench-Client", "b"),
        StatusCode::CONFLICT,
    )
    .await;
    request(
        write("move", json!({"positions":end,"duration_s":0})),
        StatusCode::BAD_REQUEST,
    )
    .await;
    let movement = json!({"tcp":goal["tcp"],"duration_s":0.3});
    let id = request(write("move", movement.clone()), StatusCode::OK).await;
    let running = get().await;
    assert!(id["id"].is_string());
    assert_eq!(running["id"], id["id"]);
    assert_eq!(running["moving"], true, "{running}");
    request(write("move", movement), StatusCode::CONFLICT).await;
    tokio::time::sleep(Duration::from_millis(350)).await;
    let done = get().await;
    assert_eq!(done["id"], id["id"]);
    assert_eq!(done["moving"], false);
    assert!(done["error"].is_null(), "{done}");
    same(pose(&done), pose(&goal));
    request(
        write(
            "move",
            json!({"positions":start["positions"],"duration_s":2}),
        ),
        StatusCode::OK,
    )
    .await;
    request(write("stop", json!({})), StatusCode::OK).await;
    let stopped = get().await;
    assert_eq!(stopped["moving"], false);
    assert_eq!(stopped["error"], "stopped");
    assert_eq!(get().await, stopped);
    request(
        write("control", json!({"action":"release"})),
        StatusCode::OK,
    )
    .await;
    task.abort();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn desktop_bearer_and_shared_writer_on_emulated_board() {
    let dir = tempfile::tempdir().unwrap();
    let journal = Journal::start(dir.path().join("events.db")).unwrap();
    let arm = ArmHandle::spawn_emulated(journal.clone()).unwrap();
    let server = server::launch_at(
        arm.clone(),
        journal.clone(),
        "test".into(),
        ([127, 0, 0, 1], 0).into(),
    )
    .await
    .unwrap();
    let base = format!("{}/v1/bench", server.base_url());
    let client = Client::new();
    let write = |path: &str, body: Value| {
        client
            .post(format!("{base}/{path}"))
            .bearer_auth("test")
            .header("X-Bench-Client", "a")
            .json(&body)
    };
    let get = || {
        request(
            client.get(format!("{base}/state")).bearer_auth("test"),
            StatusCode::OK,
        )
    };
    request(
        client.get(format!("{base}/state")),
        StatusCode::UNAUTHORIZED,
    )
    .await;
    let desktop = |action: &str, lease_id| {
        arm.control(ControlRequest {
            action: action.into(),
            client_id: "bench".into(),
            lease_id,
        })
    };
    let lease = desktop("acquire", None).await.unwrap().lease_id.unwrap();
    request(
        write("control", json!({"action":"acquire"})),
        StatusCode::CONFLICT,
    )
    .await;
    request(
        write("control", json!({"action":"renew"})),
        StatusCode::CONFLICT,
    )
    .await;
    let wait = |phase| {
        let arm = &arm;
        tokio::time::timeout(Duration::from_secs(3), async move {
            let mut rx = arm.subscribe();
            rx.wait_for(move |s| s.phase == phase).await.unwrap();
        })
    };
    wait(Phase::Disabled).await.unwrap();
    let tool = Pose {
        translation: [0., -0.062736, 0.],
        ..Pose::identity()
    };
    arm.command(CommandRequest {
        client_id: "bench".into(),
        lease_id: lease.clone(),
        generation: arm.snapshot().generation,
        request_id: "emulated-magnet".into(),
        operation: Operation::ConfigureTool {
            tcp: tool,
            tool_payload: Default::default(),
            magnet: Some(Magnet {
                diameter_m: 0.03,
                length_m: 0.03,
                axis_tcp: [0., 1., 0.],
            }),
        },
    })
    .unwrap();
    let mut rx = arm.subscribe();
    tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.magnet.is_some()))
        .await
        .unwrap()
        .unwrap();
    let configured = get().await;
    assert_eq!(configured["tcp_transform"], json!(tool));
    assert_eq!(configured["magnet"]["diameter_m"], 0.03);
    assert_ne!(configured["tcp"]["translation"], configured["links"][7]);
    arm.command(CommandRequest {
        client_id: "bench".into(),
        lease_id: lease.clone(),
        generation: arm.snapshot().generation,
        request_id: "emulated-enable".into(),
        operation: Operation::Enable,
    })
    .unwrap();
    wait(Phase::Ready).await.unwrap();
    desktop("release", Some(lease)).await.unwrap();
    request(
        write("control", json!({"action":"acquire"})),
        StatusCode::OK,
    )
    .await;
    assert!(arm.snapshot().owner.unwrap().expires_in_ms > 4500);
    assert!(desktop("acquire", None).await.is_err());
    let initial = get().await;
    assert_eq!(initial["simulation"], false);
    assert_eq!(initial["side"], arm.snapshot().side);
    let mut q: Joints = serde_json::from_value(initial["positions"].clone()).unwrap();
    q[0] += 0.025;
    let response = request(
        write("move", json!({"duration_s":0.8,"positions":q})),
        StatusCode::OK,
    )
    .await;
    assert_eq!(get().await["id"], response["id"]);
    assert_eq!(get().await["moving"], true);
    // Another caller's chosen request ID cannot turn a rejected command
    // into a terminal result for the admitted move.
    arm.command(CommandRequest {
        request_id: response["id"].as_str().unwrap().into(),
        generation: arm.snapshot().generation,
        client_id: "other".into(),
        lease_id: "invalid".into(),
        operation: Operation::Stop,
    })
    .unwrap();
    tokio::time::sleep(Duration::from_millis(60)).await;
    assert!(get().await["error"].is_null());
    wait(Phase::Ready).await.unwrap();
    let done = get().await;
    assert_eq!(done["id"], response["id"]);
    assert_eq!(done["moving"], false);
    assert!(done["error"].is_null(), "{done}");
    assert!((done["positions"][0].as_f64().unwrap() - q[0]).abs() < 0.01);
    request(write("control", json!({"action":"renew"})), StatusCode::OK).await;
    request(
        write("move", json!({"tcp":initial["tcp"],"duration_s":2.0})),
        StatusCode::OK,
    )
    .await;
    tokio::time::sleep(Duration::from_millis(240)).await;
    request(write("stop", json!({})), StatusCode::OK).await;
    let stopped = get().await;
    assert_eq!(stopped["moving"], false);
    assert!(
        stopped["error"].as_str().unwrap().contains("stopped"),
        "{stopped}"
    );
    request(
        write("control", json!({"action":"release"})),
        StatusCode::OK,
    )
    .await;
    server.shutdown().await;
    assert!(arm.shutdown(Duration::from_secs(1)));
    assert!(journal.shutdown(Duration::from_secs(1)));
}

#[tokio::test]
async fn missing_feedback_is_not_a_simulated_pose_or_a_confirmed_stop() {
    let directory = tempfile::tempdir().unwrap();
    let journal = Journal::start(directory.path().join("test.db")).unwrap();
    let arm = ArmHandle::spawn(journal.clone()).unwrap();
    let server = server::launch_at(
        arm.clone(),
        journal.clone(),
        "test".into(),
        ([127, 0, 0, 1], 0).into(),
    )
    .await
    .unwrap();
    let base = format!("{}/v1/bench", server.base_url());
    let client = Client::new();
    request(
        client.get(format!("{base}/models/manifest.json")),
        StatusCode::UNAUTHORIZED,
    )
    .await;
    verify_models(&client, &base, true).await;
    let failed = request(
        client.get(format!("{base}/state")).bearer_auth("test"),
        StatusCode::SERVICE_UNAVAILABLE,
    )
    .await;
    assert!(failed["error"].is_string());
    assert!(failed.get("positions").is_none());
    let post = |route: &str, body: Value| {
        client
            .post(format!("{base}/{route}"))
            .bearer_auth("test")
            .header("X-Bench-Client", "a")
            .json(&body)
    };
    request(
        post("preview", json!({"positions":[0,0,0,0,0,0,0]})),
        StatusCode::OK,
    )
    .await;
    request(post("control", json!({"action":"acquire"})), StatusCode::OK).await;
    request(
        post("move", json!({"positions":[0,0,0,0,0,0,0],"duration_s":1})),
        StatusCode::BAD_REQUEST,
    )
    .await;
    request(post("stop", json!({})), StatusCode::CONFLICT).await;
    server.shutdown().await;
    assert!(arm.shutdown(Duration::from_secs(1)));
    assert!(journal.shutdown(Duration::from_secs(1)));
}

#[test]
fn linear_j1_chord_from_zero_respects_bounds_and_controller_tolerance() {
    let mut sim = sim::Simulator::new().unwrap();
    // Keep this regression on the original bare flange.
    sim.model.tool = Pose::identity();
    sim.model.magnet = None;
    let start = Instant::now();
    let (model, _, _) = sim.read(start);
    let end = [0.06, 0., 0., 0., 0., 0., 0.];
    let goal = model.geometry(end).unwrap().tcp;
    let path = model.path([0.; 7], goal).unwrap();
    let bounds = model.arm.continuation_bounds(&[0.; 7]).unwrap();
    sim.submit("a", Command::Control(Action::Acquire), start)
        .unwrap();
    sim.submit(
        "a",
        Command::Move {
            id: "linear".into(),
            target: Target::Tcp(goal),
            duration_s: 0.6,
        },
        start,
    )
    .unwrap();
    for i in 0..=60 {
        let fraction = crate::trajectory::quintic_progress(i as f64 / 60.);
        let expected = path.pose(fraction).unwrap();
        let preview = model
            .preview(
                Preview {
                    positions: Some(end),
                    from: Some([0.; 7]),
                    tcp: None,
                    mode: Some(Mode::Linear),
                    fraction: Some(fraction),
                },
                None,
            )
            .unwrap();
        let (_, q, status) = sim.read(start + Duration::from_millis(i * 10));
        assert_eq!(status.error, None);
        assert_eq!(status.moving, i < 60);
        for q in [q.unwrap(), preview.positions] {
            let actual = model.geometry(q).unwrap().tcp;
            assert!(
                (0..7).all(|j| q[j] >= bounds.lower[j] - 1e-9 && q[j] <= bounds.upper[j] + 1e-9)
            );
            let err = pose_error(&actual, &expected);
            assert!(
                err[..3].iter().map(|e| e * e).sum::<f64>().sqrt() < 0.000016,
                "{i} {err:?}"
            );
            assert!(TcpPosePath::reference_matches(&expected, &actual));
        }
    }
}

async fn verify_models(client: &Client, base: &str, desktop: bool) {
    use sha2::{Digest, Sha256};
    let get = |path: &str| {
        let req = client.get(format!("{base}/models/{path}"));
        if desktop {
            req.bearer_auth("test")
        } else {
            req
        }
    };
    let manifest = request(get("manifest.json"), StatusCode::OK).await;
    for side in ["left", "right"] {
        let spec = &manifest["sides"][side];
        let urdf = get(&format!("{side}/robot.urdf"))
            .send()
            .await
            .unwrap()
            .error_for_status()
            .unwrap();
        assert_eq!(urdf.headers()["content-type"], "application/xml");
        let xml = urdf.bytes().await.unwrap();
        assert_eq!(format!("{:x}", Sha256::digest(&xml)), spec["urdf_sha256"]);
        let xml = std::str::from_utf8(&xml).unwrap();
        let meshes = spec["mesh_sha256"].as_object().unwrap();
        assert_eq!(meshes.len(), 8);
        for (file, hash) in meshes {
            assert!(xml.contains(&format!("meshes/{file}")));
            let mesh = get(&format!("{side}/meshes/{file}"))
                .send()
                .await
                .unwrap()
                .error_for_status()
                .unwrap();
            assert_eq!(mesh.headers()["content-type"], "model/stl");
            assert_eq!(
                format!("{:x}", Sha256::digest(mesh.bytes().await.unwrap())),
                *hash
            );
        }
    }
    for invalid in [
        "fk-reference.json",
        "other/robot.urdf",
        "right/meshes/Link8.STL",
        "left/meshes/%2e%2e%2frobot.urdf",
    ] {
        request(get(invalid), StatusCode::NOT_FOUND).await;
    }
}

#[test]
fn magnet_motion_tracks_the_tool_centre_and_rotates_around_it() {
    let sim = sim::Simulator::new().unwrap();
    let model = &sim.model;
    let q = [0.15, 0.65, 0.25, 1.45, 0., 0., 0.];
    let start = model.geometry(q).unwrap();
    let magnet = start.magnet.unwrap();
    assert_eq!(magnet.diameter_m, 0.03);
    let flange = model.arm.fk(&q, &Pose::identity()).unwrap();
    let radius = |a: [f64; 3], b: [f64; 3]| {
        nalgebra::Vector3::from(a).metric_distance(&nalgebra::Vector3::from(b))
    };
    assert!((radius(flange.translation, start.tcp.translation) - 0.062736).abs() < 1e-9);
    for axis in 0..3 {
        for sign in [-1., 1.] {
            let mut target = start.tcp;
            target.translation[axis] += sign * 0.001;
            let actual = model.geometry(model.solve(q, target).unwrap()).unwrap();
            assert!(radius(actual.tcp.translation, target.translation) < 1e-6);
        }
    }
    let mut goal = start.tcp;
    let [x, y, z, w] = goal.rotation;
    let rot = nalgebra::UnitQuaternion::from_axis_angle(&nalgebra::Vector3::z_axis(), 0.02)
        * nalgebra::UnitQuaternion::new_normalize(nalgebra::Quaternion::new(w, x, y, z));
    goal.rotation = rot.coords.into();
    let end = model.solve(q, goal).unwrap();
    let path = model.path(q, goal).unwrap();
    let mut max_error: f64 = 0.;
    for step in 0..=20 {
        let sample = model
            .linear_sample(q, end, path, step as f64 / 20.)
            .unwrap();
        let frame = model.geometry(sample).unwrap();
        max_error = max_error.max(radius(frame.tcp.translation, start.tcp.translation));
        assert!(max_error < 1e-6);
    }
    assert!(radius(model.geometry(end).unwrap().links[7], start.links[7]) > 0.0005);
    println!("rotation centre max error (m) {max_error}");
}
