
#[cfg(feature = "policy-tract")]
mod tract_e2e {
    use super::*;
    use armd::policy_runtime::MlpBackend;

    fn pb_varint(mut v: u64, out: &mut Vec<u8>) {
        loop {
            let b = (v & 0x7F) as u8;
            v >>= 7;
            if v == 0 {
                out.push(b);
                break;
            }
            out.push(b | 0x80);
        }
    }
    fn pb_int(field: u64, v: u64, out: &mut Vec<u8>) {
        pb_varint(field << 3, out);
        pb_varint(v, out);
    }
    fn pb_bytes(field: u64, data: &[u8], out: &mut Vec<u8>) {
        pb_varint((field << 3) | 2, out);
        pb_varint(data.len() as u64, out);
        out.extend_from_slice(data);
    }
    fn pb_str(field: u64, s: &str, out: &mut Vec<u8>) {
        pb_bytes(field, s.as_bytes(), out);
    }
    fn make_dim(d: i64) -> Vec<u8> {
        let mut out = Vec::new();
        pb_int(1, d as u64, &mut out);
        out
    }
    fn make_value_info(name: &str, dims: &[Vec<u8>]) -> Vec<u8> {
        let mut shape = Vec::new();
        for d in dims {
            pb_bytes(1, d, &mut shape);
        }
        let mut tt = Vec::new();
        pb_int(1, 1, &mut tt);
        pb_bytes(2, &shape, &mut tt);
        let mut tp = Vec::new();
        pb_bytes(1, &tt, &mut tp);
        let mut vi = Vec::new();
        pb_str(1, name, &mut vi);
        pb_bytes(2, &tp, &mut vi);
        vi
    }
    fn make_f32_tensor(name: &str, dims: &[i64], data: &[f32]) -> Vec<u8> {
        let mut t = Vec::new();
        for &d in dims {
            pb_int(1, d as u64, &mut t);
        }
        pb_int(2, 1, &mut t);
        pb_str(8, name, &mut t);
        let mut raw = Vec::with_capacity(data.len() * 4);
        for &v in data {
            raw.extend_from_slice(&v.to_le_bytes());
        }
        pb_bytes(9, &raw, &mut t);
        t
    }
    fn make_node(op: &str, inputs: &[&str], outputs: &[&str], name: &str) -> Vec<u8> {
        let mut n = Vec::new();
        for i in inputs {
            pb_str(1, i, &mut n);
        }
        for o in outputs {
            pb_str(2, o, &mut n);
        }
        pb_str(3, name, &mut n);
        pb_str(4, op, &mut n);
        n
    }
    fn transpose(w: &[f32], out_dim: usize, in_dim: usize) -> Vec<f32> {
        let mut wt = vec![0.0f32; in_dim * out_dim];
        for o in 0..out_dim {
            for i in 0..in_dim {
                wt[i * out_dim + o] = w[o * in_dim + i];
            }
        }
        wt
    }

    #[tokio::test]
    async fn tract_onnx_end_to_end() {
        let l1 = MlpLayerSpec::new(
            6,
            8,
            Activation::Relu,
            (0..48).map(|i| ((i as f32) * 0.05 - 1.0) * 0.1).collect(),
            vec![0.1, -0.05, 0.08, 0.12, -0.03, 0.07, -0.02, 0.04],
        );
        let l2 = MlpLayerSpec::new(
            8,
            6,
            Activation::Tanh,
            (0..48).map(|i| ((i as f32) * 0.07 - 1.2) * 0.05).collect(),
            vec![0.05, -0.04, 0.03, -0.02, 0.01, -0.06],
        );
        let mut ref_mlp = MlpBackend::from_layers(vec![l1.clone(), l2.clone()]).unwrap();
        let mut expected_out = [0.0f32; 6];
        ref_mlp.infer(&[0.0; 6], &mut expected_out).unwrap();

        let t_w1 = make_f32_tensor("W1", &[6, 8], &transpose(&l1.weights, 8, 6));
        let t_b1 = make_f32_tensor("B1", &[8], &l1.bias);
        let t_w2 = make_f32_tensor("W2", &[8, 6], &transpose(&l2.weights, 6, 8));
        let t_b2 = make_f32_tensor("B2", &[6], &l2.bias);
        let nodes = [
            make_node("MatMul", &["obs", "W1"], &["mm1"], "mm1"),
            make_node("Add", &["mm1", "B1"], &["a1"], "a1"),
            make_node("Relu", &["a1"], &["h1"], "r1"),
            make_node("MatMul", &["h1", "W2"], &["mm2"], "mm2"),
            make_node("Add", &["mm2", "B2"], &["a2"], "a2"),
            make_node("Tanh", &["a2"], &["act"], "t2"),
        ];
        let vi_in = make_value_info("obs", &[make_dim(1), make_dim(6)]);
        let vi_out = make_value_info("act", &[make_dim(1), make_dim(6)]);
        let mut graph = Vec::new();
        for n in nodes {
            pb_bytes(1, &n, &mut graph);
        }
        pb_str(2, "mlp", &mut graph);
        for init in [t_w1, t_b1, t_w2, t_b2] {
            pb_bytes(5, &init, &mut graph);
        }
        pb_bytes(11, &vi_in, &mut graph);
        pb_bytes(12, &vi_out, &mut graph);
        let mut opset = Vec::new();
        pb_str(1, "", &mut opset);
        pb_int(2, 13, &mut opset);
        let mut onnx = Vec::new();
        pb_int(1, 8, &mut onnx);
        pb_bytes(7, &graph, &mut onnx);
        pb_bytes(8, &opset, &mut onnx);

        let dir = tempdir().unwrap();
        let manifest = serde_json::json!({
            "format": "rebot-onnx-policy/v1",
            "name": "tract_e2e",
            "unit_mode": "rad",
            "action_dim": 6,
            "action_space": "joint_positions",
            "joint_names": ["j1", "j2", "j3", "j4", "j5", "j6"],
            "model_file": "model.onnx"
        });
        fs::write(dir.path().join("policy.json"), serde_json::to_vec(&manifest).unwrap()).unwrap();
        fs::write(dir.path().join("model.onnx"), &onnx).unwrap();

        let cfg = make_6dof_config();
        let prepared = prepare_policy(dir.path(), &cfg).unwrap();
        assert_eq!(prepared.backend_name(), "tract-onnx");

        let sup = Arc::new(ArmSupervisor::new(cfg));
        let schema = sup.get_schema().await;
        let pr = schema.capabilities.policy_runtime.unwrap();
        assert!(pr.backends.contains(&"tract".to_string()));

        let gen = sup.acquire_lease("conn-tract").await.unwrap();
        let epoch = sup.get_observation().await.epoch_id;
        let action_id = {
            let mut inner = sup.inner().write().await;
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                    epoch_id: epoch,
                    connection_id: "conn-tract".into(),
                    lease_generation: gen,
                    policy_id: "tract_e2e".into(),
                    artifact_digest: prepared.artifact_digest().to_string(),
                    backend: prepared.backend_name().to_string(),
                    mode: PolicyMode::Shadow,
                    sim_only: false,
                    max_first_step_rad: None,
                    max_step_rad: None,
                    tag: None,
                    i_am_at_the_arm: false,
                    verified_release_gate: None,
                })) } }
                .unwrap()
        };

        let runner = spawn_policy_runner(
            sup.clone(),
            action_id,
            prepared,
            25.0,
            compute_policy_deadline(Some(0.15)).unwrap(),
            None,
            None,
        );
        let _ = runner.await;

        let obs = sup.get_observation().await;
        let p = obs.policy.unwrap();
        assert_eq!(p.backend, "tract-onnx");
        assert!(p.steps > 0);
        let got = p.last_shadow_target.unwrap();
        for i in 0..6 {
            assert!(
                (got[i] - expected_out[i]).abs() < 1e-5,
                "tract e2e mismatch at {i}: got={} expected={}",
                got[i],
                expected_out[i]
            );
        }
    }

    /// ONNX MatMul/Add(/Relu) chain for `dims` = [in, h1, ..., out]; `fill` sets every weight.
    pub(super) fn mlp_onnx(dims: &[usize], fill: f32) -> Vec<u8> {
        let mut graph = Vec::new();
        let mut inits = Vec::new();
        let mut prev = "obs".to_string();
        for (k, w) in dims.windows(2).enumerate() {
            let (i, o) = (w[0], w[1]);
            let (wn, bn, mm, ad) = (format!("W{k}"), format!("B{k}"), format!("mm{k}"), format!("a{k}"));
            inits.push(make_f32_tensor(&wn, &[i as i64, o as i64], &vec![fill; i * o]));
            inits.push(make_f32_tensor(&bn, &[o as i64], &vec![0.0; o]));
            pb_bytes(1, &make_node("MatMul", &[&prev, &wn], &[&mm], &mm), &mut graph);
            let last = k + 2 == dims.len();
            let out = if last { "act".to_string() } else { format!("h{k}") };
            if last {
                pb_bytes(1, &make_node("Add", &[&mm, &bn], &[&out], &ad), &mut graph);
            } else {
                pb_bytes(1, &make_node("Add", &[&mm, &bn], &[&ad], &ad), &mut graph);
                pb_bytes(1, &make_node("Relu", &[&ad], &[&out], &format!("r{k}")), &mut graph);
            }
            prev = out;
        }
        pb_str(2, "mlp", &mut graph);
        for t in inits {
            pb_bytes(5, &t, &mut graph);
        }
        pb_bytes(11, &make_value_info("obs", &[make_dim(1), make_dim(dims[0] as i64)]), &mut graph);
        pb_bytes(12, &make_value_info("act", &[make_dim(1), make_dim(*dims.last().unwrap() as i64)]), &mut graph);
        let mut opset = Vec::new();
        pb_str(1, "", &mut opset);
        pb_int(2, 13, &mut opset);
        let mut onnx = Vec::new();
        pb_int(1, 8, &mut onnx);
        pb_bytes(7, &graph, &mut onnx);
        pb_bytes(8, &opset, &mut onnx);
        onnx
    }

    fn budget_err(bytes: &[u8]) -> String {
        match armd::policy_runtime::TractBackend::from_onnx_bytes(bytes) {
            Err(PolicyError::ResourceBudget(m)) => m,
            Err(e) => panic!("expected ResourceBudget, got {e:?}"),
            Ok(_) => panic!("expected ResourceBudget, model loaded"),
        }
    }

    /// Item 5: tract budgets are enforced before tract parses / optimizes the model.
    #[test]
    fn tract_budgets_refuse_large_models_before_loading() {
        use armd::policy_runtime::manifest::{onnx_resource_budget, MAX_ONNX_NODES};
        // within budget: loads
        let ok = mlp_onnx(&[6, 32, 6], 0.01);
        let b = onnx_resource_budget(&ok).unwrap();
        assert_eq!(b.nodes, 5);
        assert_eq!(b.param_elements, 6 * 32 + 32 + 32 * 6 + 6);
        armd::policy_runtime::TractBackend::from_onnx_bytes(&ok).unwrap();

        // node count
        let deep: Vec<usize> = std::iter::once(6).chain(std::iter::repeat_n(6, MAX_ONNX_NODES / 3 + 2)).collect();
        assert!(budget_err(&mlp_onnx(&deep, 0.0)).contains("nodes"));

        // parameter elements: a tensor that declares 2001 x 1000 (data never read)
        let mut t = Vec::new();
        pb_int(1, 2001, &mut t);
        pb_int(1, 1000, &mut t);
        pb_int(2, 1, &mut t);
        pb_str(8, "W", &mut t);
        let mut graph = Vec::new();
        pb_bytes(1, &make_node("MatMul", &["obs", "W"], &["act"], "mm"), &mut graph);
        pb_bytes(5, &t, &mut graph);
        let mut onnx = Vec::new();
        pb_int(1, 8, &mut onnx);
        pb_bytes(7, &graph, &mut onnx);
        assert!(budget_err(&onnx).contains("initializers"));

        // subgraph attribute (If/Loop body)
        let mut attr = Vec::new();
        pb_str(1, "then_branch", &mut attr);
        pb_bytes(6, &[], &mut attr);
        let mut node = make_node("If", &["c"], &["act"], "if");
        pb_bytes(5, &attr, &mut node);
        let mut graph = Vec::new();
        pb_bytes(1, &node, &mut graph);
        let mut onnx = Vec::new();
        pb_int(1, 8, &mut onnx);
        pb_bytes(7, &graph, &mut onnx);
        assert!(budget_err(&onnx).contains("subgraphs"));

        // intermediate tensors: Expand [1, 6] -> [200000, 6] (1.2 M elements) with tiny params
        let mut shape_t = Vec::new();
        pb_int(1, 2, &mut shape_t);
        pb_int(2, 7, &mut shape_t); // INT64
        pb_str(8, "shape", &mut shape_t);
        let mut raw = Vec::new();
        raw.extend_from_slice(&200_000i64.to_le_bytes());
        raw.extend_from_slice(&6i64.to_le_bytes());
        pb_bytes(9, &raw, &mut shape_t);
        let mut axes = Vec::new();
        pb_str(1, "axes", &mut axes);
        pb_int(8, 0, &mut axes);
        pb_int(20, 7, &mut axes); // INTS
        let mut reduce = make_node("ReduceMean", &["big"], &["act"], "rm");
        pb_bytes(5, &axes, &mut reduce);
        let mut graph = Vec::new();
        pb_bytes(1, &make_node("Expand", &["obs", "shape"], &["big"], "ex"), &mut graph);
        pb_bytes(1, &reduce, &mut graph);
        pb_str(2, "wide", &mut graph);
        pb_bytes(5, &shape_t, &mut graph);
        pb_bytes(11, &make_value_info("obs", &[make_dim(1), make_dim(6)]), &mut graph);
        pb_bytes(12, &make_value_info("act", &[make_dim(1), make_dim(6)]), &mut graph);
        let mut opset = Vec::new();
        pb_str(1, "", &mut opset);
        pb_int(2, 13, &mut opset);
        let mut wide = Vec::new();
        pb_int(1, 8, &mut wide);
        pb_bytes(7, &graph, &mut wide);
        pb_bytes(8, &opset, &mut wide);
        assert!(budget_err(&wide).contains("intermediate"), "{}", budget_err(&wide));
    }

    /// Largest RMLP the device accepts: 1.98 M parameters, 7.9 MB.
    pub(super) const MAX_DIMS: [usize; 5] = [6, 1024, 1024, 900, 6];

    /// Host measurement of load + per-step time for the largest allowed model of each
    /// backend (run with --ignored under /usr/bin/time -v for peak RSS).
    #[test]
    #[ignore]
    fn bench_largest_model_tract() {
        let onnx = mlp_onnx(&MAX_DIMS, 0.001);
        println!("onnx bytes {}", onnx.len());
        assert!(onnx.len() <= armd::policy_runtime::MAX_MODEL_BYTES);
        let t0 = Instant::now();
        let mut be = armd::policy_runtime::TractBackend::from_onnx_bytes(&onnx).unwrap();
        println!("tract load {:?}", t0.elapsed());
        drop(onnx);
        let (inp, mut out) = ([0.1f32; 6], [0.0f32; 6]);
        be.infer(&inp, &mut out).unwrap();
        let t0 = Instant::now();
        for _ in 0..200 { be.infer(&inp, &mut out).unwrap(); }
        println!("tract step {:?}", t0.elapsed() / 200);
    }

    #[test]
    #[ignore]
    fn bench_largest_model_rmlp() {
        let layers: Vec<MlpLayerSpec> = MAX_DIMS.windows(2).enumerate().map(|(k, w)| {
            MlpLayerSpec::new(w[0], w[1], if k + 2 == MAX_DIMS.len() { Activation::None } else { Activation::Relu }, vec![0.001; w[0] * w[1]], vec![0.0; w[1]])
        }).collect();
        let bytes = encode_rmlp_bytes(&layers).unwrap();
        drop(layers);
        println!("rmlp bytes {}", bytes.len());
        assert!(bytes.len() <= armd::policy_runtime::MAX_MODEL_BYTES);
        let t0 = Instant::now();
        let mut be = MlpBackend::from_rmlp_bytes(&bytes).unwrap();
        println!("rmlp load {:?}", t0.elapsed());
        drop(bytes);
        let (inp, mut out) = ([0.1f32; 6], [0.0f32; 6]);
        be.infer(&inp, &mut out).unwrap();
        let t0 = Instant::now();
        for _ in 0..200 { be.infer(&inp, &mut out).unwrap(); }
        println!("rmlp step {:?}", t0.elapsed() / 200);
    }

    #[test]
    #[ignore]
    fn bench_baseline_harness() {
        println!("baseline");
    }
}

#[tokio::test]
async fn live_policy_rejects_stale_joint_measurement_from_slow_inference() {
    struct SlowInferBackend;

    impl PolicyBackend for SlowInferBackend {
        fn backend_name(&self) -> &'static str {
            "slow_infer_backend"
        }
        fn input_dim(&self) -> usize {
            6
        }
        fn output_dim(&self) -> usize {
            6
        }
        fn infer(&mut self, _input: &[f32], output: &mut [f32]) -> Result<(), PolicyError> {
            std::thread::sleep(Duration::from_millis(280));
            output.copy_from_slice(&[0.05, 0.0, 0.0, 0.0, 0.0, 0.0]);
            Ok(())
        }
    }

    let dir = tempdir().unwrap();
    let layers = vec![MlpLayerSpec::new(
        6,
        6,
        Activation::None,
        vec![0.0; 36],
        vec![0.0; 6],
    )];
    write_rmlp_pack(
        dir.path(),
        &["j1", "j2", "j3", "j4", "j5", "j6"],
        "rad",
        &layers,
        serde_json::json!({}),
    );
    let snap = PolicySnapshot::load_from_dir(dir.path()).unwrap();
    let contract = StrictPolicyContract::parse(&snap.policy_json_bytes).unwrap();
    let cfg = make_6dof_config();
    let prepared = PreparedPolicy::from_backend(snap, contract, Box::new(SlowInferBackend), &cfg).unwrap();

    let sup = Arc::new(ArmSupervisor::new(cfg));
    let gen = sup.acquire_lease("conn-slow-infer").await.unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    sup.tick(0.02).await;
    let epoch = sup.get_observation().await.epoch_id;

    let action_id = {
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-slow-infer".into(),
                lease_generation: gen,
                policy_id: "slow_infer_live".into(),
                artifact_digest: prepared.artifact_digest().to_string(),
                backend: prepared.backend_name().to_string(),
                mode: PolicyMode::Live,
                sim_only: false,
                max_first_step_rad: None,
                max_step_rad: None,
                tag: None,
                i_am_at_the_arm: false,
                verified_release_gate: None,
            })) } }
            .unwrap()
    };

    let runner = spawn_policy_runner(sup.clone(), action_id, prepared, 25.0, None, None, None);
    let _ = runner.await;

    let inner = sup.inner().read().await;
    assert!(
        inner.servo_target.is_none(),
        "stale joint measurement from slow inference must not set servo_target"
    );
    assert_eq!(inner.last_action.as_ref().unwrap().state, "failed");
    let pol = inner.policy_observation().unwrap();
    assert!(!pol.active);
    assert_eq!(pol.steps, 0);
    assert_eq!(pol.stop_reason.as_deref(), Some("STALE_INPUT"));
}

mod phase2_vision {
    include!("phase2_vision_part_1.rs");
    include!("phase2_vision_part_2.rs");
}

mod phase3_release_gate_tests {
    include!("phase3_release_gate_tests_part_1.rs");
    include!("phase3_release_gate_tests_part_2.rs");
}



/// Review item 1: real-hardware policy start needs an operator session, and a production
/// release is authorized only by supervised runs that armd recorded itself.
mod device_qualification_tests {
    use super::phase3_release_gate_tests::make_valid_gate;
    use super::*;
    use armd::policy_runtime::qualification::{load_records, MIN_SUPERVISED_PASSES};
    use tokio_tungstenite::tungstenite::client::IntoClientRequest;

    fn start(epoch: u64, gen: u64, digest: &str, gate: &armd::policy_runtime::VerifiedReleaseGate) -> PolicyRunStart {
        PolicyRunStart {
            epoch_id: epoch,
            connection_id: "conn-q".into(),
            lease_generation: gen,
            policy_id: "p_q".into(),
            artifact_digest: digest.into(),
            backend: "mlp".into(),
            mode: PolicyMode::Live,
            sim_only: false,
            max_first_step_rad: None,
            max_step_rad: None,
            tag: None,
            i_am_at_the_arm: true,
            verified_release_gate: Some(gate.clone()),
        }
    }

    fn code(e: &ArmError) -> String {
        match e {
            ArmError::Rejected { code, .. } => code.clone(),
            other => format!("{other:?}"),
        }
    }

    #[tokio::test]
    async fn production_release_needs_device_recorded_supervised_passes() {
        let dir = tempdir().unwrap();
        let layers = vec![MlpLayerSpec::new(6, 6, Activation::None, vec![0.0; 36], vec![0.0; 6])];
        let digest = write_rmlp_pack(dir.path(), &["j1", "j2", "j3", "j4", "j5", "j6"], "rad", &layers, serde_json::json!({}));
        let mut cfg = make_6dof_config();
        cfg.profile_id = Some("so-arm101".into());
        let prepared = prepare_policy(dir.path(), &cfg).unwrap();
        let deployment = ActiveDeploymentContext {
            scene_id: "pcb_suction".into(),
            tool_id: "suction".into(),
            calibration_digest: EMPTY_CALIBRATION_DIGEST.into(),
        };
        let verify = |tier: &str, speed: f64| {
            let mut raw = make_valid_gate(&digest, tier, "so101", 25, speed, "rad");
            raw["calibration_digest"] = serde_json::json!(EMPTY_CALIBRATION_DIGEST);
            ReleaseGate::parse_and_verify(&raw, &digest, &cfg, prepared.contract(), 25.0, &deployment).unwrap()
        };
        let supervised = verify("supervised_first_run", 0.3);
        // make_valid_gate adds a caller-supplied `supervised_real_run_record` {passed: true}
        let production = verify("production_release", 0.7);

        let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(DummyRealDriver::new(6))));
        sup.set_follower("so-arm101").await;
        let gen = sup.acquire_lease("conn-q").await.unwrap();
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
        sup.tick(0.02).await;
        let epoch = sup.get_observation().await.epoch_id;
        let ledger_dir = tempdir().unwrap();
        let ledger = ledger_dir.path().join("policy_qualification.jsonl");

        let mut inner = sup.inner().write().await;
        // no ledger configured: refused
        inner.policy_ledger_path = None;
        let e = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, start(epoch, gen, &digest, &production))) } }.unwrap_err();
        assert_eq!(code(&e), "QUALIFICATION_REQUIRED", "{e:?}");

        // empty ledger: the caller's own run record does not count
        inner.policy_ledger_path = Some(ledger.clone());
        let e = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, start(epoch, gen, &digest, &production))) } }.unwrap_err();
        assert_eq!(code(&e), "QUALIFICATION_REQUIRED", "{e:?}");

        // supervised runs that end at their deadline are recorded as passes
        for i in 0..MIN_SUPERVISED_PASSES {
            let id = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, start(epoch, gen, &digest, &supervised))) } }.unwrap();
            assert!(inner.finish_policy_run(id, "MAX_SECONDS"));
            if i + 1 < MIN_SUPERVISED_PASSES {
                let e = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, start(epoch, gen, &digest, &production))) } }.unwrap_err();
                assert_eq!(code(&e), "QUALIFICATION_REQUIRED", "after {} passes: {e:?}", i + 1);
            }
        }
        let id = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, start(epoch, gen, &digest, &production))) } }.expect("qualified");
        assert!(inner.stop_policy_run(Some(id), "STOPPED"));

        // a supervised run that is stopped is recorded as a failure and revokes the release
        let id = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, start(epoch, gen, &digest, &supervised))) } }.unwrap();
        inner.set_policy_period_us(id, 40_000);
        inner.record_policy_step_timing(id, 1_500, 60_000);
        assert!(inner.stop_policy_run(Some(id), "STOPPED"));
        let e = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, start(epoch, gen, &digest, &production))) } }.unwrap_err();
        assert_eq!(code(&e), "QUALIFICATION_REQUIRED", "{e:?}");

        let records = load_records(&ledger).unwrap();
        assert_eq!(records.len(), MIN_SUPERVISED_PASSES + 1, "production runs are not recorded");
        assert!(records[..MIN_SUPERVISED_PASSES].iter().all(|r| r.passed && r.stop_reason == "MAX_SECONDS"));
        let last = records.last().unwrap();
        assert!(!last.passed);
        assert_eq!(last.stop_reason, "STOPPED");
        assert_eq!(last.policy_sha256, digest.to_ascii_lowercase());
        assert_eq!(last.tier, "supervised_first_run");
        assert!((last.max_speed_scale - 0.3).abs() < 1e-12);
        assert_eq!((last.scene_id.as_str(), last.tool_id.as_str(), last.fps), ("pcb_suction", "suction", 25));
        let stats = last.policy_stats.expect("policy_stats in the ledger record");
        assert_eq!((stats.steps, stats.overruns, stats.skipped, stats.period_us), (1, 1, 1, 40_000));
        assert_eq!(stats.infer_us.max, 1_500);
    }

    async fn send_cmd(ws: &mut tokio_tungstenite::WebSocketStream<tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>>,
                      req_id: u64, gen: u64, epoch: u64, path: &str, body: serde_json::Value) -> serde_json::Value {
        ws.send(Message::Text(serde_json::json!({"type": "command", "request_id": req_id, "generation": gen,
            "epoch_id": epoch, "path": path, "body": body}).to_string().into())).await.unwrap();
        tokio::time::timeout(Duration::from_secs(3), async {
            loop {
                let v: serde_json::Value = serde_json::from_str(&ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
                if v["type"] == "command_ack" || v["type"] == "command_reject" { return v; }
            }
        }).await.unwrap()
    }

    #[tokio::test]
    async fn real_arm_policy_start_needs_operator_session_and_stop_does_not() {
        let sandbox_dir = tempdir().unwrap();
        let sandbox = Arc::new(SandboxState::new(sandbox_dir.path().to_path_buf()));
        let pack = sandbox_dir.path().join("policies").join("auth_pack");
        fs::create_dir_all(&pack).unwrap();
        let layers = vec![MlpLayerSpec::new(6, 6, Activation::None, vec![0.0; 36], vec![0.0; 6])];
        write_rmlp_pack(&pack, &["j1", "j2", "j3", "j4", "j5", "j6"], "rad", &layers, serde_json::json!({}));
        let sup = Arc::new(ArmSupervisor::new(make_6dof_config()).with_driver(Box::new(DummyRealDriver::new(6))));
        sup.set_follower("rebot-dm").await;
        let _exec = sup
            .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(
                Duration::from_millis(20),
            ))
            .await
            .unwrap();
        let auth = OperatorAuth::enforced("123456", 1800);
        let router = create_router_with_sandbox(sup.clone(), auth.clone(), sandbox.clone());
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr: SocketAddr = listener.local_addr().unwrap();
        tokio::spawn(async move { axum::serve(listener, router).await.unwrap(); });

        async fn ws_with(addr: SocketAddr, token: Option<&str>) -> tokio_tungstenite::WebSocketStream<tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>> {
            let mut req = format!("ws://{addr}/api/v1/ws").into_client_request().unwrap();
            if let Some(t) = token {
                req.headers_mut().insert("authorization", format!("Bearer {t}").parse().unwrap());
            }
            connect_async(req).await.unwrap().0
        }
        async fn lease(ws: &mut tokio_tungstenite::WebSocketStream<tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>>) -> u64 {
            ws.send(Message::Text(serde_json::json!({"type": "acquire_lease", "client_id": "auth_q"}).to_string().into())).await.unwrap();
            loop {
                let v: serde_json::Value = serde_json::from_str(&ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
                if v["type"] == "lease_granted" { return v["generation"].as_u64().unwrap(); }
            }
        }
        let epoch = sup.get_observation().await.epoch_id;
        let shadow = serde_json::json!({"policy_id": "auth_pack", "mode": "shadow", "fps": 10.0});

        // program session (no token): start refused in every mode, stop allowed
        let mut ws = ws_with(addr, None).await;
        let gen = lease(&mut ws).await;
        let r = send_cmd(&mut ws, 1, gen, epoch, "/api/v1/action/policy/start", shadow.clone()).await;
        assert_eq!((r["type"].as_str(), r["code"].as_str()), (Some("command_reject"), Some("OPERATOR_REQUIRED")), "{r}");
        let r = send_cmd(&mut ws, 2, gen, epoch, "/api/v1/action/policy/start",
            serde_json::json!({"policy_id": "auth_pack", "mode": "live", "fps": 25.0, "i_am_at_the_arm": true})).await;
        assert_eq!(r["code"], "OPERATOR_REQUIRED", "{r}");
        let r = send_cmd(&mut ws, 3, gen, epoch, "/api/v1/action/policy/stop", serde_json::json!({})).await;
        assert_eq!(r["type"], "command_ack", "{r}");
        // REST stub classifies the same way
        let rest = reqwest::Client::new().post(format!("http://{addr}/api/v1/action/policy/start")).json(&shadow).send().await.unwrap();
        assert_eq!(rest.status(), 403);
        drop(ws);
        tokio::time::sleep(Duration::from_millis(100)).await;

        // operator session: shadow start accepted
        let unlock: serde_json::Value = reqwest::Client::new().post(format!("http://{addr}/api/v1/auth/unlock"))
            .json(&serde_json::json!({"pin": "123456"})).send().await.unwrap().json().await.unwrap();
        let token = unlock["token"].as_str().unwrap().to_string();
        let mut op = ws_with(addr, Some(&token)).await;
        let gen = lease(&mut op).await;
        let r = send_cmd(&mut op, 1, gen, epoch, "/api/v1/action/policy/start", shadow.clone()).await;
        assert_eq!(r["type"], "command_ack", "{r}");
        let r = send_cmd(&mut op, 2, gen, epoch, "/api/v1/action/policy/stop", serde_json::json!({})).await;
        assert_eq!(r["type"], "command_ack", "{r}");

        // session locked while the pack loads: the recheck after loading refuses the start
        sandbox.set_policy_load_delay_ms(300);
        op.send(Message::Text(serde_json::json!({"type": "command", "request_id": 3, "generation": gen, "epoch_id": epoch,
            "path": "/api/v1/action/policy/start", "body": shadow}).to_string().into())).await.unwrap();
        tokio::time::sleep(Duration::from_millis(80)).await;
        auth.lock(Some(&token));
        let r = tokio::time::timeout(Duration::from_secs(3), async {
            loop {
                let v: serde_json::Value = serde_json::from_str(&op.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
                if v["type"] == "command_ack" || v["type"] == "command_reject" { return v; }
            }
        }).await.unwrap();
        assert_eq!((r["type"].as_str(), r["code"].as_str()), (Some("command_reject"), Some("OPERATOR_REQUIRED")), "{r}");
        assert!(sup.get_observation().await.policy.as_ref().is_none_or(|p| !p.active));
    }
}

/// Review fixes 2-4 and 7: stale targets, stale-vision hold, control-loop discards, gripper cap.
mod review_fix_tests {
    use super::*;
    use armd::policy_runtime::max_policy_input_age_ms;

    /// Returns `out` after sleeping `sleep_ms` on every call.
    pub(super) struct DelayBackend {
        pub sleep_ms: u64,
        pub out: Vec<f32>,
        pub calls: Arc<AtomicUsize>,
    }
    impl PolicyBackend for DelayBackend {
        fn backend_name(&self) -> &'static str { "mock-delay" }
        fn input_dim(&self) -> usize { self.out.len() }
        fn output_dim(&self) -> usize { self.out.len() }
        fn infer(&mut self, _input: &[f32], output: &mut [f32]) -> Result<(), PolicyError> {
            self.calls.fetch_add(1, Ordering::SeqCst);
            std::thread::sleep(Duration::from_millis(self.sleep_ms));
            output.copy_from_slice(&self.out);
            Ok(())
        }
    }

    pub(super) fn prepared_with(cfg: &ArmConfig, backend: Box<dyn PolicyBackend>, extra: serde_json::Value) -> PreparedPolicy {
        let dir = tempdir().unwrap();
        let n = cfg.dof;
        let names: Vec<String> = cfg.limits.iter().map(|l| l.name.clone()).collect();
        let names: Vec<&str> = names.iter().map(String::as_str).collect();
        let layers = vec![MlpLayerSpec::new(n, n, Activation::None, vec![0.0; n * n], vec![0.0; n])];
        write_rmlp_pack(dir.path(), &names, "rad", &layers, extra);
        let snap = PolicySnapshot::load_from_dir(dir.path()).unwrap();
        let contract = StrictPolicyContract::parse(&snap.policy_json_bytes).unwrap();
        PreparedPolicy::from_backend(snap, contract, backend, cfg).unwrap()
    }

    pub(super) async fn begin_live(sup: &Arc<ArmSupervisor>, conn: &str, prepared: &PreparedPolicy) -> (u64, u64) {
        let gen = sup.acquire_lease(conn).await.unwrap();
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
        sup.tick(0.02).await;
        let epoch = sup.get_observation().await.epoch_id;
        let mut inner = sup.inner().write().await;
        let id = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: conn.into(),
                lease_generation: gen,
                policy_id: "review".into(),
                artifact_digest: prepared.artifact_digest().to_string(),
                backend: prepared.backend_name().to_string(),
                mode: PolicyMode::Live,
                sim_only: false,
                max_first_step_rad: None,
                max_step_rad: None,
                tag: None,
                i_am_at_the_arm: false,
                verified_release_gate: None,
            })) } }
            .unwrap();
        (id, epoch)
    }

    #[test]
    fn input_age_bound_follows_fps() {
        assert_eq!(max_policy_input_age_ms(10.0), 200);
        assert_eq!(max_policy_input_age_ms(20.0), 100);
        assert_eq!(max_policy_input_age_ms(25.0), 80);
        assert_eq!(max_policy_input_age_ms(50.0), 50);
        assert_eq!(max_policy_input_age_ms(1.0), 200);
        assert_eq!(max_policy_input_age_ms(f64::NAN), 200);
    }

    /// Item 2: inference slower than the bound while feedback, ticks and heartbeats continue:
    /// the late result never becomes the servo target and the run ends STALE_INPUT.
    #[tokio::test]
    async fn slow_inference_target_is_refused_as_stale() {
        let cfg = make_6dof_config();
        let calls = Arc::new(AtomicUsize::new(0));
        let prepared = prepared_with(&cfg, Box::new(DelayBackend { sleep_ms: 250, out: vec![0.1, 0.0, 0.0, 0.0, 0.0, 0.0], calls: calls.clone() }), serde_json::json!({}));
        let sup = Arc::new(ArmSupervisor::new(cfg));
        let (id, epoch) = begin_live(&sup, "conn-stale", &prepared).await;
        let start = sup.get_observation().await.positions.clone();
        let runner = spawn_policy_runner(sup.clone(), id, prepared, 20.0, compute_policy_deadline(Some(2.0)).unwrap(), None, None);
        let mut saw_target = false;
        for _ in 0..30 {
            tokio::time::sleep(Duration::from_millis(20)).await;
            let _ = sup.heartbeat("conn-stale", epoch).await;
            sup.tick(0.02).await;
            saw_target |= sup.inner().read().await.servo_target.is_some();
        }
        let _ = runner.await;
        assert!(calls.load(Ordering::SeqCst) >= 1);
        assert!(!saw_target, "a stale target reached the servo loop");
        let obs = sup.get_observation().await;
        let p = obs.policy.unwrap();
        assert_eq!(p.stop_reason.as_deref(), Some("STALE_INPUT"));
        assert_eq!(p.steps, 0);
        assert_eq!(obs.positions, start, "the arm moved on a stale target");
        assert_eq!(obs.action.as_ref().and_then(|a| a.code.as_deref()), Some("STALE_INPUT"));
    }

    /// Item 3: when the runner holds on stale vision, the live target is dropped at once and
    /// the arm brakes; it does not keep tracking the last target.
    #[tokio::test]
    async fn stale_vision_hold_brakes_immediately() {
        use super::phase2_vision::{make_12_to_6_layers, make_detection, MockVisionSource};
        use armd::grasp::BoxFuture;
        use armd::policy_runtime::PolicyVisionFrame;
        use std::sync::atomic::AtomicBool;
        let dir = tempdir().unwrap();
        write_rmlp_pack(dir.path(), &["j1", "j2", "j3", "j4", "j5", "j6"], "rad", &make_12_to_6_layers(),
            serde_json::json!({"vision": {"source": "detector", "layout": "top1_box_norm_v1", "max_staleness_ms": 150, "on_stale": "hold"}}));
        let mut cfg = make_6dof_config();
        // slow joints: the arm cannot catch up with the target, so it is still tracking one
        // when the frames go stale
        for l in &mut cfg.limits { l.max_velocity = 0.3; }
        let prepared = prepare_policy(dir.path(), &cfg).unwrap();
        let sup = Arc::new(ArmSupervisor::new(cfg));
        let (id, epoch) = begin_live(&sup, "conn-vhold", &prepared).await;
        let stale = Arc::new(AtomicBool::new(false));
        let stale_c = stale.clone();
        let src = MockVisionSource::new_async(move |after, _| {
            let stale = stale_c.load(Ordering::SeqCst);
            let fut: BoxFuture<'static, Result<Option<PolicyVisionFrame>, String>> = Box::pin(async move {
                tokio::time::sleep(Duration::from_millis(10)).await;
                Ok(Some(PolicyVisionFrame {
                    frame_id: after + 1,
                    captured_at: Some(if stale { Instant::now() - Duration::from_secs(1) } else { Instant::now() }),
                    detections: vec![make_detection("cube", 0.9, [0.6, 0.4, 0.9, 0.6])],
                    model_generation: Some(1),
                }))
            });
            fut
        });
        let runner = spawn_policy_runner(sup.clone(), id, prepared, 20.0, compute_policy_deadline(Some(3.0)).unwrap(), Some(src), None);
        // move for a while
        for _ in 0..25 {
            tokio::time::sleep(Duration::from_millis(20)).await;
            let _ = sup.heartbeat("conn-vhold", epoch).await;
            sup.tick(0.02).await;
        }
        let moving = sup.inner().read().await.commanded_velocities[0];
        assert!(moving.abs() > 0.05, "arm should be moving before the hold, v={moving} {:?} {:?}", sup.get_observation().await.policy, sup.get_observation().await.action);
        stale.store(true, Ordering::SeqCst);
        // the runner sees the stale frame within a period or two (well before the 200 ms
        // motion-frame timeout that would otherwise drop the target)
        let t_stale = Instant::now();
        let mut held = false;
        while t_stale.elapsed() < Duration::from_millis(130) {
            tokio::time::sleep(Duration::from_millis(10)).await;
            let _ = sup.heartbeat("conn-vhold", epoch).await;
            if sup.inner().read().await.servo_target.is_none() { held = true; break; }
            sup.tick(0.02).await;
        }
        assert!(held, "stale-vision hold left the servo target in place");
        // from here on, every tick brakes: |v| never grows and reaches zero
        let mut prev = sup.inner().read().await.commanded_velocities[0].abs();
        let mut speeds = vec![prev];
        for _ in 0..30 {
            let _ = sup.heartbeat("conn-vhold", epoch).await;
            sup.tick(0.02).await;
            let inner = sup.inner().read().await;
            assert!(inner.servo_target.is_none(), "a target came back during the hold");
            let v = inner.commanded_velocities[0].abs();
            speeds.push(v);
            assert!(v <= prev + 1e-4, "speed grew during the hold: {speeds:?}");
            prev = v;
            drop(inner);
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        assert!(prev < 1e-3, "arm did not stop during the hold: {speeds:?}");
        assert!(sup.get_observation().await.policy.unwrap().active, "hold keeps the run active");
        sup.inner().write().await.stop_policy_run(Some(id), "STOPPED");
        let _ = runner.await;
    }

    /// Open-loop ramp on j1: `step_rad` more on every call, whatever the input.
    struct RampBackend { k: f32, step_rad: f32 }
    impl PolicyBackend for RampBackend {
        fn backend_name(&self) -> &'static str { "mock-ramp" }
        fn input_dim(&self) -> usize { 6 }
        fn output_dim(&self) -> usize { 6 }
        fn infer(&mut self, _input: &[f32], output: &mut [f32]) -> Result<(), PolicyError> {
            self.k += 1.0;
            output.fill(0.0);
            output[0] = self.k * self.step_rad;
            Ok(())
        }
    }

    /// Item 4: increments that are each valid but outrun a slow joint make the control loop
    /// discard the target; the policy action ends failed with that reason, not MAX_SECONDS.
    #[tokio::test]
    async fn control_loop_discard_ends_the_policy_action() {
        let mut cfg = make_6dof_config();
        for l in &mut cfg.limits { l.max_velocity = 0.3; }
        let prepared = prepared_with(&cfg, Box::new(RampBackend { k: 0.0, step_rad: 0.1 }), serde_json::json!({}));
        let sup = Arc::new(ArmSupervisor::new(cfg));
        let (id, epoch) = begin_live(&sup, "conn-discard", &prepared).await;
        let runner = spawn_policy_runner(sup.clone(), id, prepared, 20.0, compute_policy_deadline(Some(1.5)).unwrap(), None, None);
        for _ in 0..90 {
            tokio::time::sleep(Duration::from_millis(20)).await;
            let _ = sup.heartbeat("conn-discard", epoch).await;
            sup.tick(0.02).await;
            if !sup.inner().read().await.policy_run_active() { break; }
        }
        let _ = runner.await;
        let obs = sup.get_observation().await;
        let p = obs.policy.unwrap();
        assert_eq!(p.stop_reason.as_deref(), Some("SERVO_TARGET_DISCARDED"), "{p:?}");
        let a = obs.action.unwrap();
        assert_eq!((a.state.as_str(), a.code.as_deref()), ("failed", Some("SERVO_TARGET_DISCARDED")));
        assert!(sup.inner().read().await.servo_target.is_none());
    }

    /// Item 4: a runner that stops submitting (slower than the motion-frame timeout) ends the
    /// action with TARGET_TIMEOUT when the control loop drops the target.
    #[tokio::test]
    async fn control_loop_frame_timeout_ends_the_policy_action() {
        let cfg = make_6dof_config();
        let mut inner_cfg = cfg.clone();
        for l in &mut inner_cfg.limits { l.max_velocity = 0.3; }
        let prepared = prepared_with(&inner_cfg, Box::new(DelayBackend { sleep_ms: 0, out: vec![0.2, 0.0, 0.0, 0.0, 0.0, 0.0], calls: Arc::new(AtomicUsize::new(0)) }), serde_json::json!({}));
        let sup = Arc::new(ArmSupervisor::new(inner_cfg));
        let (id, epoch) = begin_live(&sup, "conn-timeout", &prepared).await;
        // one step by hand, then nothing: the target stays until the frame timeout
        sup.inner().write().await.policy_step(id, vec![0.2, 0.0, 0.0, 0.0, 0.0, 0.0], Some(0)).unwrap();
        for _ in 0..20 {
            tokio::time::sleep(Duration::from_millis(20)).await;
            let _ = sup.heartbeat("conn-timeout", epoch).await;
            sup.tick(0.02).await;
        }
        let obs = sup.get_observation().await;
        let a = obs.action.unwrap();
        assert_eq!((a.state.as_str(), a.code.as_deref()), ("failed", Some("TARGET_TIMEOUT")), "{:?}", obs.policy);
        drop(prepared);
    }

    /// Item 5: budgets checked before parsing: model file size and the JSON MLP size.
    #[test]
    fn model_and_json_size_budgets_are_checked_before_parsing() {
        use armd::policy_runtime::{MlpBackend, MAX_MLP_JSON_BYTES, MAX_MODEL_BYTES};
        // 4 MiB + 1 of whitespace is not parsed at all
        let big = vec![b' '; MAX_MLP_JSON_BYTES + 1];
        assert!(matches!(MlpBackend::from_json_bytes(&big), Err(PolicyError::ResourceBudget(_))));
        // a model file over the package limit is refused before it is read
        let dir = tempdir().unwrap();
        let layers = vec![MlpLayerSpec::new(6, 6, Activation::None, vec![0.0; 36], vec![0.0; 6])];
        write_rmlp_pack(dir.path(), &["j1", "j2", "j3", "j4", "j5", "j6"], "rad", &layers, serde_json::json!({}));
        fs::write(dir.path().join("model.rmlp"), vec![0u8; MAX_MODEL_BYTES + 1]).unwrap();
        let err = PolicySnapshot::load_from_dir(dir.path()).err().unwrap();
        assert!(matches!(err, PolicyError::ResourceBudget(_)), "{err:?}");
        let arm: ArmError = err.into();
        assert!(matches!(arm, ArmError::Rejected { status: 413, ref code, .. } if code == "POLICY_TOO_LARGE"));
    }

    /// Item 6: full shape validation of inputs.state / outputs.action.
    #[test]
    fn manifest_shapes_are_validated_on_every_axis() {
        let parse = |state: serde_json::Value, action: serde_json::Value| {
            let pj = serde_json::json!({
                "format": "rebot-onnx-policy/v1", "unit_mode": "rad", "action_dim": 6,
                "action_space": "joint_positions", "joint_names": ["j1", "j2", "j3", "j4", "j5", "j6"],
                "model_file": "model.rmlp",
                "inputs": {"state": {"shape": state}}, "outputs": {"action": {"shape": action}}
            });
            StrictPolicyContract::parse(&serde_json::to_vec(&pj).unwrap())
        };
        let j = |v: serde_json::Value| v;
        assert!(parse(j(serde_json::json!([6])), j(serde_json::json!([1, 6]))).is_ok());
        assert!(parse(j(serde_json::json!([1, 6])), j(serde_json::json!([6]))).is_ok());
        for bad in [
            serde_json::json!([]),            // empty
            serde_json::json!([10, 6]),       // history window
            serde_json::json!([1, 1, 6]),     // extra axis
            serde_json::json!([0, 6]),        // zero axis
            serde_json::json!([-1, 6]),       // negative / dynamic
            serde_json::json!(["batch", 6]),  // symbolic
            serde_json::json!([1, 7]),        // wrong width
            serde_json::json!([1.5, 6]),      // non-integer
        ] {
            assert!(parse(bad.clone(), serde_json::json!([1, 6])).is_err(), "state shape {bad} accepted");
            assert!(parse(serde_json::json!([1, 6]), bad.clone()).is_err(), "action shape {bad} accepted");
        }
    }
}


/// Start speed gate: warm-up inference time against the run's period.
mod speed_gate_tests {
    use super::review_fix_tests::{prepared_with, DelayBackend};
    use super::*;
    use armd::policy_runtime::{SpeedGateReport, WARMUP_INFERENCES, WARMUP_MAX_TOTAL};

    type Ws = tokio_tungstenite::WebSocketStream<tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>>;

    pub(super) async fn ws_cmd(ws: &mut Ws, req_id: u64, gen: u64, path: &str, body: serde_json::Value) -> serde_json::Value {
        ws.send(Message::Text(
            serde_json::json!({"type": "command", "request_id": req_id, "generation": gen, "epoch_id": 1, "path": path, "body": body})
                .to_string()
                .into(),
        ))
        .await
        .unwrap();
        tokio::time::timeout(Duration::from_secs(5), async {
            loop {
                let txt = ws.next().await.unwrap().unwrap().into_text().unwrap();
                let v: serde_json::Value = serde_json::from_str(&txt).unwrap();
                if (v["type"] == "command_ack" || v["type"] == "command_reject") && v["request_id"] == req_id {
                    return v;
                }
            }
        })
        .await
        .unwrap()
    }

    /// Server with RT executor, one uploaded pack and a WS holding the lease with torque on.
    pub(super) async fn rig(policy_id: &str) -> (Arc<ArmSupervisor>, armd::rt_core::executor::RtExecutorHandle, Arc<SandboxState>, SocketAddr, Ws, u64, tempfile::TempDir) {
        let sandbox_dir = tempdir().unwrap();
        let sandbox = Arc::new(SandboxState::new(sandbox_dir.path().to_path_buf()));
        let sup = Arc::new(ArmSupervisor::new(make_6dof_config()));
        let exec = sup
            .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(
                Duration::from_millis(20),
            ))
            .await
            .unwrap();
        let router = create_router_with_sandbox(sup.clone(), OperatorAuth::disabled(), sandbox.clone());
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr: SocketAddr = listener.local_addr().unwrap();
        tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });
        let client = reqwest::Client::new();
        upload_rmlp_pack(&client, addr, policy_id, vec![0.0; 6], serde_json::json!({})).await;
        let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
        ws.send(Message::Text(serde_json::json!({"type": "acquire_lease", "client_id": "speed"}).to_string().into()))
            .await
            .unwrap();
        let gen = loop {
            let msg: serde_json::Value = serde_json::from_str(&ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
            if msg["type"] == "lease_granted" {
                break msg["generation"].as_u64().unwrap();
            }
        };
        let ack = ws_cmd(&mut ws, 1, gen, "/api/v1/torque", serde_json::json!({"enable": true})).await;
        assert_eq!(ack["type"], "command_ack", "{ack}");
        (sup, exec, sandbox, addr, ws, gen, sandbox_dir)
    }

    #[test]
    fn slow_backend_is_too_slow_for_live_and_allowed_for_shadow() {
        let cfg = make_6dof_config();
        let calls = Arc::new(AtomicUsize::new(0));
        let mut prepared = prepared_with(&cfg, Box::new(DelayBackend { sleep_ms: 30, out: vec![0.0; 6], calls: calls.clone() }), serde_json::json!({}));
        let warmup = prepared.warmup(WARMUP_INFERENCES, WARMUP_MAX_TOTAL).unwrap();
        assert_eq!(calls.load(Ordering::SeqCst), WARMUP_INFERENCES);
        assert_eq!(warmup.n, (WARMUP_INFERENCES - 1) as u64, "first inference discarded");
        assert!(warmup.p50 >= 30_000 && warmup.max >= warmup.p50, "{warmup:?}");

        // 25 fps: period 40 ms, the gate is p50 > 20 ms
        let report = SpeedGateReport::new(warmup, 25.0);
        assert_eq!(report.period_us, 40_000);
        assert!(report.too_slow);
        assert_eq!(report.max_fps, 500_000 / warmup.p50);
        assert!(report.max_fps <= 16, "{report:?}");
        let err = report.check(PolicyMode::Live).unwrap_err();
        let ArmError::Rejected { status, code, message } = err else { panic!("unexpected {err:?}") };
        assert_eq!((status, code.as_str()), (422, "POLICY_TOO_SLOW"));
        for part in [
            format!("p50 {} us", warmup.p50),
            format!("max {} us", warmup.max),
            "40000 us period".to_string(),
            format!("at most {} fps", report.max_fps),
        ] {
            assert!(message.contains(&part), "{message} lacks {part}");
        }
        report.check(PolicyMode::Shadow).unwrap();

        // the same model at 5 fps (period 200 ms) passes
        let slow_rate = SpeedGateReport::new(warmup, 5.0);
        assert!(!slow_rate.too_slow);
        slow_rate.check(PolicyMode::Live).unwrap();
    }

    #[test]
    fn warmup_stops_at_its_time_bound() {
        let cfg = make_6dof_config();
        let calls = Arc::new(AtomicUsize::new(0));
        let mut prepared = prepared_with(&cfg, Box::new(DelayBackend { sleep_ms: 100, out: vec![0.0; 6], calls: calls.clone() }), serde_json::json!({}));
        let warmup = prepared.warmup(WARMUP_INFERENCES, Duration::from_millis(250)).unwrap();
        assert_eq!(calls.load(Ordering::SeqCst), 3);
        assert_eq!(warmup.n, 2);
    }

    #[tokio::test]
    async fn ws_live_start_refused_when_too_slow_and_shadow_starts_flagged() {
        let (_sup, _exec, sandbox, _addr, mut ws, gen, _dir) = rig("slow_pol").await;

        // fast model: the ACK carries the warm-up and too_slow false
        let ack = ws_cmd(&mut ws, 2, gen, "/api/v1/action/policy/start", serde_json::json!({"policy_id": "slow_pol", "mode": "live", "fps": 25.0, "max_seconds": 5.0})).await;
        assert_eq!(ack["type"], "command_ack", "{ack}");
        assert_eq!(ack["too_slow"], false, "{ack}");
        assert_eq!(ack["warmup_infer_us"]["n"], 9, "{ack}");
        assert!(ack["warmup_infer_us"]["p50"].as_u64().is_some() && ack["warmup_infer_us"]["max"].as_u64().is_some(), "{ack}");
        assert_eq!(ack["period_us"], 40_000);
        let stop = ws_cmd(&mut ws, 3, gen, "/api/v1/action/policy/stop", serde_json::json!({})).await;
        assert_eq!(stop["type"], "command_ack", "{stop}");

        // every inference now takes >= 30 ms; at 25 fps the gate is 20 ms
        sandbox.set_policy_infer_delay_ms(30);
        for (i, mode) in ["live", "live_sim"].into_iter().enumerate() {
            let rej = ws_cmd(&mut ws, 10 + i as u64, gen, "/api/v1/action/policy/start", serde_json::json!({"policy_id": "slow_pol", "mode": mode, "fps": 25.0, "max_seconds": 5.0})).await;
            assert_eq!(rej["type"], "command_reject", "{mode}: {rej}");
            assert_eq!(rej["code"], "POLICY_TOO_SLOW", "{mode}: {rej}");
            assert_eq!(rej["too_slow"], true, "{rej}");
            let p50 = rej["warmup_infer_us"]["p50"].as_u64().unwrap();
            assert!(p50 >= 30_000, "{rej}");
            let msg = rej["message"].as_str().unwrap();
            assert!(msg.contains(&format!("p50 {p50} us")) && msg.contains("40000 us period") && msg.contains(&format!("at most {} fps", rej["max_fps"])), "{msg}");
        }

        let ack = ws_cmd(&mut ws, 20, gen, "/api/v1/action/policy/start", serde_json::json!({"policy_id": "slow_pol", "mode": "shadow", "fps": 25.0, "max_seconds": 5.0})).await;
        assert_eq!(ack["type"], "command_ack", "{ack}");
        assert_eq!(ack["too_slow"], true, "{ack}");
        assert!(ack["warmup_infer_us"]["p50"].as_u64().unwrap() >= 30_000, "{ack}");
        assert_eq!(ack["warmup_infer_us"]["n"], 9, "{ack}");
        assert!(ack["max_fps"].as_u64().unwrap() <= 16, "{ack}");
        let stop = ws_cmd(&mut ws, 21, gen, "/api/v1/action/policy/stop", serde_json::json!({})).await;
        assert_eq!(stop["stopped"], true, "{stop}");
    }
}

/// `policy_stats` in the action status of a `policy` action.
mod policy_stats_tests {
    use super::review_fix_tests::{prepared_with, DelayBackend};
    use super::*;
    use armd::policy_runtime::{PolicyStepStats, POLICY_STATS_RING};

    /// Sleeps `slow_ms` on every `every`-th call, else `fast_ms`.
    struct SometimesSlow {
        calls: Arc<AtomicUsize>,
        every: usize,
        fast_ms: u64,
        slow_ms: u64,
    }
    impl PolicyBackend for SometimesSlow {
        fn backend_name(&self) -> &'static str { "mock-sometimes-slow" }
        fn input_dim(&self) -> usize { 6 }
        fn output_dim(&self) -> usize { 6 }
        fn infer(&mut self, _input: &[f32], output: &mut [f32]) -> Result<(), PolicyError> {
            let n = self.calls.fetch_add(1, Ordering::SeqCst) + 1;
            std::thread::sleep(Duration::from_millis(if n.is_multiple_of(self.every) { self.slow_ms } else { self.fast_ms }));
            output.fill(0.0);
            Ok(())
        }
    }

    async fn begin_shadow(sup: &Arc<ArmSupervisor>, prepared: &PreparedPolicy) -> u64 {
        let gen = sup.acquire_lease("conn-stats").await.unwrap();
        sup.tick(0.02).await;
        let epoch = sup.get_observation().await.epoch_id;
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-stats".into(),
                lease_generation: gen,
                policy_id: "stats".into(),
                artifact_digest: prepared.artifact_digest().to_string(),
                backend: prepared.backend_name().to_string(),
                mode: PolicyMode::Shadow,
                sim_only: false,
                max_first_step_rad: None,
                max_step_rad: None,
                tag: None,
                i_am_at_the_arm: false,
                verified_release_gate: None,
            })) } }
            .unwrap()
    }

    /// Run until the deadline, keeping the lease alive; returns the final action status.
    async fn run_to_end(sup: &Arc<ArmSupervisor>, id: u64, prepared: PreparedPolicy, fps: f64, secs: f64) -> (armd::motion::ActionStatus, Vec<armd::motion::PolicyStats>) {
        let epoch = sup.get_observation().await.epoch_id;
        let runner = spawn_policy_runner(sup.clone(), id, prepared, fps, compute_policy_deadline(Some(secs)).unwrap(), None, None);
        let mut running = Vec::new();
        while !runner.is_finished() {
            tokio::time::sleep(Duration::from_millis(50)).await;
            let _ = sup.heartbeat("conn-stats", epoch).await;
            let obs = sup.get_observation().await;
            if let Some(a) = obs.action.as_ref().filter(|a| a.id == id && a.state == "running") {
                running.extend(a.policy_stats);
            }
        }
        let _ = runner.await;
        let obs = sup.get_observation().await;
        (obs.action.clone().unwrap(), running)
    }

    #[test]
    fn step_stats_ring_and_percentiles() {
        let mut s = PolicyStepStats::default();
        s.set_period_us(10_000);
        assert_eq!(s.report().infer_us, armd::motion::PolicyInferUs::default());
        for i in 1..=100u64 {
            s.record(i * 10, 1_000);
        }
        let r = s.report();
        assert_eq!((r.steps, r.overruns, r.skipped, r.period_us), (100, 0, 0, 10_000));
        assert_eq!((r.infer_us.p50, r.infer_us.p99, r.infer_us.max), (500, 990, 1000));
        // a step of 2.5 periods: one overrun, two periods without a target
        s.record(9_000, 25_000);
        let r = s.report();
        assert_eq!((r.steps, r.overruns, r.skipped), (101, 1, 2));
        assert_eq!(r.infer_us.max, 9_000);
        // the ring keeps only the last POLICY_STATS_RING inferences
        for _ in 0..POLICY_STATS_RING {
            s.record(7, 1_000);
        }
        let r = s.report();
        assert_eq!((r.infer_us.p50, r.infer_us.p99, r.infer_us.max), (7, 7, 7));
        assert_eq!(r.steps, 101 + POLICY_STATS_RING as u64);
    }

    #[tokio::test]
    async fn fast_backend_counts_steps_without_overruns() {
        let cfg = make_6dof_config();
        let calls = Arc::new(AtomicUsize::new(0));
        let prepared = prepared_with(&cfg, Box::new(DelayBackend { sleep_ms: 1, out: vec![0.0; 6], calls: calls.clone() }), serde_json::json!({}));
        let sup = Arc::new(ArmSupervisor::new(cfg));
        let id = begin_shadow(&sup, &prepared).await;
        let (action, running) = run_to_end(&sup, id, prepared, 10.0, 1.0).await;
        assert_eq!(action.kind, "policy");
        assert_eq!(action.state, "done", "{action:?}");
        let stats = action.policy_stats.expect("final policy_stats");
        assert_eq!(stats.steps, calls.load(Ordering::SeqCst) as u64);
        assert!(stats.steps >= 5, "{stats:?}");
        assert_eq!(stats.overruns, 0, "{stats:?}");
        assert_eq!(stats.skipped, 0, "{stats:?}");
        assert_eq!(stats.period_us, 100_000);
        assert!(stats.infer_us.p50 >= 1_000 && stats.infer_us.p99 >= stats.infer_us.p50 && stats.infer_us.max >= stats.infer_us.p99, "{stats:?}");
        assert!(!running.is_empty() && running.iter().any(|s| s.steps > 0), "policy_stats while running: {running:?}");
        // serialized for the SDK
        let v = serde_json::to_value(&action).unwrap();
        assert_eq!(v["policy_stats"]["steps"], stats.steps);
        for k in ["overruns", "skipped", "period_us"] {
            assert!(v["policy_stats"][k].is_u64(), "{v}");
        }
        for k in ["p50", "p99", "max"] {
            assert!(v["policy_stats"]["infer_us"][k].is_u64(), "{v}");
        }
    }

    #[tokio::test]
    async fn sometimes_slow_backend_counts_overruns_and_skipped_periods() {
        let cfg = make_6dof_config();
        let calls = Arc::new(AtomicUsize::new(0));
        // 20 fps (50 ms); every third inference takes 130 ms
        let backend = SometimesSlow { calls: calls.clone(), every: 3, fast_ms: 1, slow_ms: 130 };
        let prepared = prepared_with(&cfg, Box::new(backend), serde_json::json!({}));
        let sup = Arc::new(ArmSupervisor::new(cfg));
        let id = begin_shadow(&sup, &prepared).await;
        let (action, _) = run_to_end(&sup, id, prepared, 20.0, 1.5).await;
        let stats = action.policy_stats.expect("final policy_stats");
        assert_eq!(stats.period_us, 50_000);
        assert!(stats.overruns > 0, "{stats:?}");
        assert!(stats.overruns < stats.steps, "{stats:?}");
        assert!(stats.skipped >= 2 * stats.overruns, "130 ms steps skip two 50 ms periods: {stats:?}");
        assert!(stats.infer_us.max >= 130_000, "{stats:?}");
    }

    #[test]
    fn non_policy_actions_carry_no_policy_stats() {
        let mut inner = armd::SupervisorInner::new(make_6dof_config());
        let id = inner.begin_action("move_to", None);
        let a = inner.last_action.clone().unwrap();
        assert_eq!(a.id, id);
        assert!(a.policy_stats.is_none());
        assert!(serde_json::to_value(&a).unwrap().get("policy_stats").is_none());
    }
}

/// `DELETE /api/v1/sandbox/policies/{id}` against the full router.
mod policy_delete_tests {
    use super::speed_gate_tests::{rig, ws_cmd};
    use super::*;

    #[tokio::test]
    async fn delete_is_refused_while_a_run_uses_the_pack() {
        let (_sup, _exec, sandbox, addr, mut ws, gen, _dir) = rig("busy_pol").await;
        let client = reqwest::Client::new();
        let url = format!("http://{addr}/api/v1/sandbox/policies/busy_pol");
        let ack = ws_cmd(&mut ws, 2, gen, "/api/v1/action/policy/start", serde_json::json!({"policy_id": "busy_pol", "mode": "shadow", "fps": 20.0, "max_seconds": 10.0})).await;
        assert_eq!(ack["type"], "command_ack", "{ack}");

        let r = client.delete(&url).send().await.unwrap();
        assert_eq!(r.status(), 409);
        let v: serde_json::Value = r.json().await.unwrap();
        assert_eq!(v["code"], "POLICY_IN_USE", "{v}");
        assert!(sandbox.policy_dir("busy_pol").is_some());

        let stop = ws_cmd(&mut ws, 3, gen, "/api/v1/action/policy/stop", serde_json::json!({})).await;
        assert_eq!(stop["stopped"], true, "{stop}");
        let mut deleted = false;
        for _ in 0..40 {
            let r = client.delete(&url).send().await.unwrap();
            if r.status() == 200 {
                deleted = true;
                break;
            }
            assert_eq!(r.status(), 409);
            tokio::time::sleep(Duration::from_millis(15)).await;
        }
        assert!(deleted, "pack delete did not succeed after policy/stop");
        assert!(sandbox.policy_dir("busy_pol").is_none());

        // a start on the deleted pack fails cleanly
        let rej = ws_cmd(&mut ws, 4, gen, "/api/v1/action/policy/start", serde_json::json!({"policy_id": "busy_pol", "mode": "shadow", "fps": 20.0})).await;
        assert_eq!(rej["code"], "POLICY_NOT_FOUND", "{rej}");
    }

    #[tokio::test]
    async fn delete_needs_an_operator_session() {
        let sandbox_dir = tempdir().unwrap();
        let pack = sandbox_dir.path().join("policies").join("op_pol");
        fs::create_dir_all(&pack).unwrap();
        let layers = vec![MlpLayerSpec::new(6, 6, Activation::None, vec![0.0; 36], vec![0.0; 6])];
        write_rmlp_pack(&pack, &["j1", "j2", "j3", "j4", "j5", "j6"], "rad", &layers, serde_json::json!({}));
        let sandbox = Arc::new(SandboxState::new(sandbox_dir.path().to_path_buf()));
        let sup = Arc::new(ArmSupervisor::new(make_6dof_config()));
        let auth = OperatorAuth::enforced("123456", 1800);
        sup.set_operator_auth_enforced(true).await;
        let router = create_router_with_sandbox(sup.clone(), auth, sandbox.clone());
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr: SocketAddr = listener.local_addr().unwrap();
        tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });
        let client = reqwest::Client::new();
        let url = format!("http://{addr}/api/v1/sandbox/policies/op_pol");

        // reads stay open
        assert_ne!(client.get(&url).send().await.unwrap().status(), 403);
        let r = client.delete(&url).send().await.unwrap();
        assert_eq!(r.status(), 403);
        let v: serde_json::Value = r.json().await.unwrap();
        assert_eq!(v["code"], "OPERATOR_REQUIRED", "{v}");
        assert!(sandbox.policy_dir("op_pol").is_some());

        let unlock: serde_json::Value = client
            .post(format!("http://{addr}/api/v1/auth/unlock"))
            .json(&serde_json::json!({"pin": "123456"}))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        let token = unlock["token"].as_str().unwrap();
        let r = client.delete(&url).bearer_auth(token).send().await.unwrap();
        assert_eq!(r.status(), 200);
        assert!(sandbox.policy_dir("op_pol").is_none());
    }
}
