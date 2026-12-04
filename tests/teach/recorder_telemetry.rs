//! Recorder timing telemetry tests (Task A5-v2a):
//! - Mock recordings (both RT executor and legacy ring) emit all 8 Parquet columns with exact
//!   Arrow types/nullability, strictly increasing `release_seq`, `null` `fb_rx_t`/`fb_seq`,
//!   and `out_submitted_mask` / `out_disposition` matching submitted axes.
//! - Hardware-driver recordings capture per-axis `fb_rx_t` (same monotonic clock as `timestamp`),
//!   driver per-frame `fb_seq` (or `null` when the driver exposes none), and exact submitted /
//!   deferred / rejected / none dispositions & axis masks.
//! - Legacy 3-column episodes remain readable and adoptable by `EpisodeStore` / `rebot-dataset`
//!   equivalent readers, and new 8-column episodes remain readable by 3-column-only readers.

use std::fs::File;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use arrow::array::{
    Array, ArrayRef, AsArray, Float32Array, Float64Array, Int32Array, ListArray, RecordBatch,
    UInt32Array, UInt64Array, UInt8Array,
};
use arrow::buffer::OffsetBuffer;
use arrow::datatypes::{DataType, Field, Schema};
use parquet::arrow::arrow_reader::ParquetRecordBatchReaderBuilder;
use parquet::arrow::ArrowWriter;

use armd::driver::{
    ArmDriver, ArmDriverError, BoundedTxExt, DriverCapabilities, EnableState, JointTarget,
    TxBatchOutcome,
};
use armd::model::JointState;
use armd::recording::{
    read_frame_telemetry_from_parquet, read_frames_from_parquet, write_frames_to_parquet,
    write_frames_to_parquet_with_telemetry, EpisodeStore, FrameTelemetry, OutputDisposition,
    ParquetRecordingError, RecordFrame, RecorderSampleTelemetry,
};
use armd::rt_core::executor::{ExecutorConfig, PanicPolicy};
use armd::rt_core::mailbox::MAX_DOF;
use armd::rt_core::recorder::RecorderSample;
use armd::teach::{RecorderOwner, Stopped, Stopper};
use armd::{ArmConfig, ArmSupervisor};

const DT: f64 = 0.02;

fn test_config_6dof() -> ArmConfig {
    ArmConfig {
        dof: 6,
        joint_names: (1..=6).map(|i| format!("joint_{i}")).collect(),
        limits: (1..=6)
            .map(|i| armd::JointLimit::new(format!("joint_{i}"), -2.0, 2.0, 2.0, 5.0))
            .collect(),
        home_positions: vec![0.0; 6],
        lease_timeout_ms: 600_000,
        ..Default::default()
    }
}

async fn arm_mock_or_driver(sup: &ArmSupervisor) {
    let mut inner = sup.inner().write().await;
    inner.lease_enabled = false;
    let stamp = inner.current_admission_stamp();
    let admitted = inner.check_admission(stamp).unwrap();
    armd::SupervisorInner::enable_torque(admitted).unwrap();
}

async fn save_legacy(sup: &ArmSupervisor) -> Box<armd::recording::EpisodeSidecar> {
    match sup
        .stop_recording_as(Stopper::Owner(RecorderOwner::LegacyRest), true, Some("ok"), None)
        .await
        .unwrap()
    {
        Stopped::Saved { sidecar, .. } => sidecar,
        Stopped::Discarded => panic!("unexpected discard"),
    }
}

fn assert_exact_telemetry_schema(path: &std::path::Path) -> Arc<Schema> {
    let file = File::open(path).unwrap();
    let builder = ParquetRecordBatchReaderBuilder::try_new(file).unwrap();
    let schema = builder.schema().clone();
    let fields: Vec<(&str, &DataType, bool)> = schema
        .fields()
        .iter()
        .map(|f| (f.name().as_str(), f.data_type(), f.is_nullable()))
        .collect();
    let f32_list = DataType::List(Arc::new(Field::new("item", DataType::Float32, true)));
    let f64_list = DataType::List(Arc::new(Field::new("item", DataType::Float64, true)));
    let u64_list = DataType::List(Arc::new(Field::new("item", DataType::UInt64, true)));
    let expected: Vec<(&str, &DataType, bool)> = vec![
        ("timestamp", &DataType::Float64, false),
        ("observation.state", &f32_list, false),
        ("action", &f32_list, false),
        ("release_seq", &DataType::UInt64, true),
        ("fb_rx_t", &f64_list, true),
        ("fb_seq", &u64_list, true),
        ("out_submitted_mask", &DataType::UInt32, true),
        ("out_disposition", &DataType::UInt8, true),
    ];
    assert_eq!(fields, expected, "unexpected Parquet schema: {schema:#?}");
    schema
}

#[test]
fn rt_recorder_sample_types_are_copy_and_bounded() {
    fn assert_copy<T: Copy>() {}
    assert_copy::<OutputDisposition>();
    assert_copy::<RecorderSampleTelemetry>();
    assert_copy::<RecorderSample>();
    const { assert!(MAX_DOF <= 8) };
    assert!(std::mem::size_of::<RecorderSampleTelemetry>() <= 256);
    assert!(std::mem::size_of::<RecorderSample>() <= 512);
}

#[tokio::test]
async fn mock_recording_emits_schema_increasing_release_seq_and_masks() {
    let tmp = tempfile::tempdir().unwrap();
    let sup = Arc::new(ArmSupervisor::new(test_config_6dof()));
    sup.set_episodes_dir(Some(tmp.path().to_path_buf())).await;

    // 1) Legacy mock recording: 3 disarmed ticks -> arm -> 5 armed ticks.
    sup.start_recording(None, None).await.unwrap();
    for _ in 0..3 {
        sup.tick(DT).await;
    }
    arm_mock_or_driver(&sup).await;
    for _ in 0..5 {
        sup.tick(DT).await;
    }
    let sidecar = save_legacy(&sup).await;
    let pq_path = sup.episode_store().await.path_of(&sidecar.id).unwrap();

    let schema = assert_exact_telemetry_schema(&pq_path);
    let frames = read_frames_from_parquet(&pq_path).unwrap();
    let telemetry = read_frame_telemetry_from_parquet(&pq_path).unwrap();
    assert_eq!(frames.len(), 8);
    assert_eq!(telemetry.len(), 8);

    // release_seq strictly increasing across every row.
    for w in telemetry.windows(2) {
        let a = w[0].release_seq.expect("release_seq present");
        let b = w[1].release_seq.expect("release_seq present");
        assert!(b > a, "release_seq must strictly increase: {a} -> {b}");
    }
    // Mock has no hardware driver => fb_rx_t and fb_seq are null on every row.
    for (i, t) in telemetry.iter().enumerate() {
        assert!(t.fb_rx_t.is_none(), "mock row {i} fb_rx_t must be null");
        assert!(t.fb_seq.is_none(), "mock row {i} fb_seq must be null");
    }
    // Disarmed rows (0..3): mask == 0, disposition == 3 (None).
    for (i, t) in telemetry[..3].iter().enumerate() {
        assert_eq!(t.out_submitted_mask, Some(0), "disarmed row {i}");
        assert_eq!(t.out_disposition, Some(OutputDisposition::None.as_u8()), "disarmed row {i}");
    }
    // Armed rows (3..8): mask == 0b11_1111 (6 axes), disposition == 0 (Submitted).
    let expected_mask = (1u32 << 6) - 1;
    for (i, t) in telemetry[3..].iter().enumerate() {
        assert_eq!(t.out_submitted_mask, Some(expected_mask), "armed row {}", i + 3);
        assert_eq!(t.out_disposition, Some(OutputDisposition::Submitted.as_u8()), "armed row {}", i + 3);
    }

    // Print schema + 5 rows (rows 1..=5 covering both disarmed and armed) for inspection/evidence.
    eprintln!("=== MOCK PARQUET SCHEMA ===");
    for f in schema.fields() {
        eprintln!("  {}: {:?} (nullable={})", f.name(), f.data_type(), f.is_nullable());
    }
    eprintln!("=== MOCK PARQUET SAMPLE ROWS (5 rows) ===");
    for i in 1..6 {
        let f = &frames[i];
        let t = &telemetry[i];
        eprintln!(
            "  row={i} ts={:.6} state_len={} action_len={} release_seq={:?} fb_rx_t={:?} fb_seq={:?} out_submitted_mask={:?} out_disposition={:?}",
            f.timestamp,
            f.observation_state.len(),
            f.action.len(),
            t.release_seq,
            t.fb_rx_t,
            t.fb_seq,
            t.out_submitted_mask,
            t.out_disposition
        );
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn mock_executor_recording_emits_telemetry_columns_and_masks() {
    let tmp = tempfile::tempdir().unwrap();
    let sup = Arc::new(ArmSupervisor::new(test_config_6dof()));
    sup.set_episodes_dir(Some(tmp.path().to_path_buf())).await;
    arm_mock_or_driver(&sup).await;

    let mut ecfg = ExecutorConfig::for_tests(Duration::from_millis(10));
    ecfg.panic_policy = PanicPolicy::StopExecutor;
    let exec = sup.start_executor(ecfg).await.unwrap();
    let dl = Instant::now() + Duration::from_secs(3);
    while sup.hub().latest().is_none() {
        assert!(Instant::now() < dl, "executor failed to publish");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }

    sup.start_recording(None, None).await.unwrap();
    let rec_dl = Instant::now() + Duration::from_secs(3);
    while sup.get_recording_state().await.1 < 6 {
        assert!(Instant::now() < rec_dl, "executor recorder produced too few frames");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    let sidecar = save_legacy(&sup).await;
    exec.stop_and_join();

    let pq_path = sup.episode_store().await.path_of(&sidecar.id).unwrap();
    assert_exact_telemetry_schema(&pq_path);
    let telemetry = read_frame_telemetry_from_parquet(&pq_path).unwrap();
    assert!(telemetry.len() >= 6);
    for w in telemetry.windows(2) {
        assert!(w[1].release_seq.unwrap() > w[0].release_seq.unwrap());
    }
    let full_mask = (1u32 << 6) - 1;
    assert!(telemetry.iter().all(|t| {
        t.fb_rx_t.is_none()
            && t.fb_seq.is_none()
            && t.out_submitted_mask == Some(full_mask)
            && t.out_disposition == Some(OutputDisposition::Submitted.as_u8())
    }));
}

#[derive(Clone)]
struct DriverControl {
    provide_seqs: bool,
    missing_axis: Option<usize>,
    write_mode: WriteMode,
}

#[derive(Clone, Copy)]
enum WriteMode {
    Complete(u64),
    Deferred { sent_mask: u64 },
    LeaseFenced,
    Expired,
}

struct TelemetryTestDriver {
    dof: usize,
    enabled: bool,
    q: Vec<f32>,
    rx_at: Vec<Option<Instant>>,
    seqs: Vec<u64>,
    last_sent_mask: u64,
    ctrl: Arc<Mutex<DriverControl>>,
}

impl TelemetryTestDriver {
    fn new(dof: usize, ctrl: Arc<Mutex<DriverControl>>) -> Self {
        let now = Instant::now();
        Self {
            dof,
            enabled: false,
            q: vec![0.0; dof],
            rx_at: vec![Some(now); dof],
            seqs: vec![0; dof],
            last_sent_mask: 0,
            ctrl,
        }
    }
}

impl BoundedTxExt for TelemetryTestDriver {
    fn last_target_tx_sent_mask(&self) -> u64 {
        self.last_sent_mask
    }

    fn tx_frame_max_age(&self) -> Duration {
        Duration::from_millis(200)
    }
}

impl ArmDriver for TelemetryTestDriver {
    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            velocity_feedback: true,
            torque_feedback: true,
            temperature_feedback: true,
            torque_feedforward: false,
            enable_feedback: true,
            load_feedback: false,
        }
    }

    fn enable_state(&self) -> EnableState {
        if self.enabled {
            EnableState::Enabled
        } else {
            EnableState::Disabled
        }
    }

    fn is_feedback_valid(&self) -> bool {
        true
    }

    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        self.rx_at.iter().map(|t| t.map(|at| at.elapsed())).collect()
    }

    fn feedback_instants(&self) -> Vec<Option<Instant>> {
        self.rx_at.clone()
    }

    fn feedback_seqs(&self) -> Vec<u64> {
        if self.ctrl.lock().unwrap().provide_seqs {
            self.seqs.clone()
        } else {
            Vec::new()
        }
    }

    fn feedback_receive_instants(&self) -> Vec<Option<Instant>> {
        self.rx_at.clone()
    }

    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        out.clear();
        out.extend(self.rx_at.iter().map(|t| t.map(|at| at.elapsed())));
    }

    fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
        self.rx_at.len() == dof
            && self
                .rx_at
                .iter()
                .all(|t| t.is_none_or(|at| at.elapsed() <= max_age))
    }

    fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        out.clear();
        out.extend_from_slice(&self.rx_at);
    }

    fn feedback_seqs_into(&self, out: &mut Vec<u64>) {
        out.clear();
        if self.ctrl.lock().unwrap().provide_seqs {
            out.extend_from_slice(&self.seqs);
        }
    }

    fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        out.clear();
        out.extend_from_slice(&self.rx_at);
    }

    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        let mut out = Vec::with_capacity(self.dof);
        self.read_joint_states_into(&mut out)?;
        Ok(out)
    }

    fn read_joint_states_into(&mut self, out: &mut Vec<JointState>) -> Result<(), ArmDriverError> {
        let now = Instant::now();
        let missing = self.ctrl.lock().unwrap().missing_axis;
        out.clear();
        for i in 0..self.dof {
            out.push(JointState {
                position: self.q[i],
                velocity: 0.0,
                torque: 0.0,
                temperature: 30.0,
            });
            if missing == Some(i) {
                self.rx_at[i] = None;
            } else {
                self.rx_at[i] = Some(now);
                self.seqs[i] += 1;
            }
        }
        Ok(())
    }

    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        for (i, t) in targets.iter().enumerate().take(self.dof) {
            self.q[i] = t.position;
        }
        Ok(())
    }

    fn write_joint_targets_bounded(
        &mut self,
        targets: &[JointTarget],
    ) -> Result<TxBatchOutcome, ArmDriverError> {
        let mode = self.ctrl.lock().unwrap().write_mode;
        match mode {
            WriteMode::Complete(mask) => {
                self.last_sent_mask = mask;
                self.write_joint_targets(targets)?;
                Ok(TxBatchOutcome::Complete)
            }
            WriteMode::Deferred { sent_mask } => {
                self.last_sent_mask = sent_mask;
                Ok(TxBatchOutcome::Deferred { pending: 2 })
            }
            WriteMode::LeaseFenced => {
                self.last_sent_mask = 0;
                Err(ArmDriverError::LeaseFenced)
            }
            WriteMode::Expired => {
                self.last_sent_mask = 0b0011;
                Ok(TxBatchOutcome::Expired { dropped: 1, pending: 0 })
            }
        }
    }

    fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
        self.enabled = enable;
        Ok(())
    }

    fn tx_ext(&self) -> Option<&dyn BoundedTxExt> {
        Some(self)
    }

    fn tx_ext_mut(&mut self) -> Option<&mut dyn BoundedTxExt> {
        Some(self)
    }
}

#[tokio::test]
async fn driver_recording_captures_fb_rx_t_fb_seq_and_dispositions() {
    let tmp = tempfile::tempdir().unwrap();
    let cfg = ArmConfig {
        dof: 4,
        joint_names: (1..=4).map(|i| format!("joint_{i}")).collect(),
        limits: (1..=4)
            .map(|i| armd::JointLimit::new(format!("joint_{i}"), -2.0, 2.0, 2.0, 5.0))
            .collect(),
        home_positions: vec![0.0; 4],
        lease_timeout_ms: 600_000,
        ..Default::default()
    };
    let ctrl = Arc::new(Mutex::new(DriverControl {
        provide_seqs: true,
        missing_axis: None,
        write_mode: WriteMode::Complete(0b1111),
    }));
    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(TelemetryTestDriver::new(4, ctrl.clone()))));
    sup.set_episodes_dir(Some(tmp.path().to_path_buf())).await;
    // Prime feedback & arm.
    sup.tick(DT).await;
    arm_mock_or_driver(&sup).await;
    sup.start_recording(None, None).await.unwrap();

    // Tick 0: Complete with all 4 axes submitted + all 4 axes have fb_rx_t and fb_seq.
    sup.tick(DT).await;

    // Tick 1: Deferred with partial submitted mask 0b0101 + axis 3 missing fb_rx_t.
    {
        let mut c = ctrl.lock().unwrap();
        c.write_mode = WriteMode::Deferred { sent_mask: 0b0101 };
        c.missing_axis = Some(3);
    }
    sup.tick(DT).await;

    // Tick 2: Rejected (LeaseFenced) + driver exposes NO feedback seqs.
    {
        let mut c = ctrl.lock().unwrap();
        c.write_mode = WriteMode::LeaseFenced;
        c.missing_axis = None;
        c.provide_seqs = false;
    }
    sup.tick(DT).await;

    // Tick 3: Rejected (Expired) => partial non-hold mask is not in TickOutput => out_submitted_mask is null.
    {
        let mut c = ctrl.lock().unwrap();
        c.write_mode = WriteMode::Expired;
        c.provide_seqs = true;
    }
    sup.tick(DT).await;

    let sidecar = save_legacy(&sup).await;
    let pq_path = sup.episode_store().await.path_of(&sidecar.id).unwrap();
    assert_exact_telemetry_schema(&pq_path);

    let frames = read_frames_from_parquet(&pq_path).unwrap();
    let tele = read_frame_telemetry_from_parquet(&pq_path).unwrap();
    assert_eq!(frames.len(), 4);
    assert_eq!(tele.len(), 4);

    // Row 0: Submitted (0), mask 0b1111, real fb_rx_t (same clock as timestamp), real fb_seq.
    assert_eq!(tele[0].out_disposition, Some(OutputDisposition::Submitted.as_u8()));
    assert_eq!(tele[0].out_submitted_mask, Some(0b1111));
    let rx0 = tele[0].fb_rx_t.as_ref().expect("row 0 fb_rx_t present");
    assert_eq!(rx0.len(), 4);
    for (j, t) in rx0.iter().enumerate() {
        let t = t.expect("axis instant present");
        assert!(
            t.is_finite() && (frames[0].timestamp - t).abs() < 1.0,
            "axis {j} fb_rx_t={t} must share monotonic clock with timestamp={}",
            frames[0].timestamp
        );
    }
    let seq0 = tele[0].fb_seq.as_ref().expect("row 0 fb_seq present");
    assert_eq!(seq0.len(), 4);
    assert!(seq0.iter().all(|s| s.is_some_and(|v| v >= 1)));

    // Row 1: Deferred (1), partial mask 0b0101, axis 3 null in fb_rx_t.
    assert_eq!(tele[1].out_disposition, Some(OutputDisposition::Deferred.as_u8()));
    assert_eq!(tele[1].out_submitted_mask, Some(0b0101));
    let rx1 = tele[1].fb_rx_t.as_ref().expect("row 1 fb_rx_t present");
    assert!(rx1[0].is_some() && rx1[1].is_some() && rx1[2].is_some() && rx1[3].is_none());
    let seq1 = tele[1].fb_seq.as_ref().expect("row 1 fb_seq present");
    assert!(seq1[0].unwrap() > seq0[0].unwrap(), "driver fb_seq advances on fresh reply");
    assert_eq!(seq1[3], seq0[3], "missing axis keeps prior driver seq");

    // Row 2: Rejected (2), mask 0, driver stopped exposing seqs => fb_seq is row-level null.
    assert_eq!(tele[2].out_disposition, Some(OutputDisposition::Rejected.as_u8()));
    assert_eq!(tele[2].out_submitted_mask, Some(0));
    assert!(tele[2].fb_rx_t.is_some());
    assert!(tele[2].fb_seq.is_none(), "fb_seq must be null when driver exposes none");

    // Row 3: Expired => Rejected (2), out_submitted_mask is null (not falsely 0).
    assert_eq!(tele[3].out_disposition, Some(OutputDisposition::Rejected.as_u8()));
    assert_eq!(tele[3].out_submitted_mask, None);

    // Strictly increasing release_seq.
    for w in tele.windows(2) {
        assert!(w[0].release_seq.unwrap() < w[1].release_seq.unwrap());
    }
}

#[test]
fn old_three_column_episodes_and_older_readers_remain_compatible() {
    let dir = tempfile::tempdir().unwrap();

    // 1. Write a genuine legacy 3-column Parquet file (no timing telemetry columns).
    let legacy_path = dir.path().join("legacy_ep.parquet");
    let item_field = Arc::new(Field::new("item", DataType::Float32, true));
    let legacy_schema = Arc::new(Schema::new(vec![
        Field::new("timestamp", DataType::Float64, false),
        Field::new("observation.state", DataType::List(item_field.clone()), false),
        Field::new("action", DataType::List(item_field.clone()), false),
    ]));
    let ts: ArrayRef = Arc::new(Float64Array::from(vec![0.0, 0.02, 0.04]));
    let obs: ArrayRef = Arc::new(ListArray::new(
        item_field.clone(),
        OffsetBuffer::from_lengths([2usize, 2, 2]),
        Arc::new(Float32Array::from(vec![0.1f32, 0.2, 0.3, 0.4, 0.5, 0.6])),
        None,
    ));
    let act: ArrayRef = Arc::new(ListArray::new(
        item_field,
        OffsetBuffer::from_lengths([2usize, 2, 2]),
        Arc::new(Float32Array::from(vec![0.15f32, 0.25, 0.35, 0.45, 0.55, 0.65])),
        None,
    ));
    let batch = RecordBatch::try_new(legacy_schema.clone(), vec![ts, obs, act]).unwrap();
    let mut writer = ArrowWriter::try_new(File::create(&legacy_path).unwrap(), legacy_schema, None).unwrap();
    writer.write(&batch).unwrap();
    writer.close().unwrap();

    // Rust Parquet reader + telemetry reader + EpisodeStore adoption all handle old 3-column files.
    let read_frames = read_frames_from_parquet(&legacy_path).unwrap();
    assert_eq!(read_frames.len(), 3);
    assert!((read_frames[1].timestamp - 0.02).abs() < 1e-9);
    assert_eq!(read_frames[2].observation_state, vec![0.5, 0.6]);

    let read_tele = read_frame_telemetry_from_parquet(&legacy_path).unwrap();
    assert_eq!(read_tele, vec![FrameTelemetry::default(); 3]);

    let store = EpisodeStore::new(Some(dir.path().to_path_buf()));
    let report = store
        .load(&[0.0, 0.0], &["j1".into(), "j2".into()], Some("test"), 50.0)
        .unwrap();
    assert_eq!(report.legacy_adopted, vec!["legacy_ep"]);
    assert_eq!(store.get("legacy_ep").unwrap().frames, 3);

    // 2. Write a new 8-column Parquet file and verify an older 3-column-only reader
    //    (equivalent to `rebot-dataset` reading only timestamp / observation.state / action)
    //    ignores the extra nullable columns cleanly.
    let new_path = dir.path().join("new_ep.parquet");
    let new_tele = vec![
        FrameTelemetry {
            release_seq: Some(10),
            fb_rx_t: Some(vec![Some(0.001), None]),
            fb_seq: Some(vec![Some(5), None]),
            out_submitted_mask: Some(0b11),
            out_disposition: Some(0),
        },
        FrameTelemetry {
            release_seq: Some(11),
            fb_rx_t: None,
            fb_seq: None,
            out_submitted_mask: Some(0),
            out_disposition: Some(3),
        },
        FrameTelemetry {
            release_seq: Some(12),
            fb_rx_t: Some(vec![Some(0.041), Some(0.042)]),
            fb_seq: Some(vec![Some(6), Some(7)]),
            out_submitted_mask: Some(0b01),
            out_disposition: Some(1),
        },
    ];
    write_frames_to_parquet_with_telemetry(&new_path, &read_frames, Some(&new_tele), None).unwrap();

    // Strict 3-column-only projection reader (older reader ignoring new columns).
    let reader = ParquetRecordBatchReaderBuilder::try_new(File::open(&new_path).unwrap())
        .unwrap()
        .build()
        .unwrap();
    let mut old_reader_rows = 0usize;
    for b in reader {
        let b = b.unwrap();
        let s = b.schema();
        let ts_c = b.column(s.index_of("timestamp").unwrap()).as_any().downcast_ref::<Float64Array>().unwrap();
        let obs_c = b.column(s.index_of("observation.state").unwrap()).as_any().downcast_ref::<ListArray>().unwrap();
        let act_c = b.column(s.index_of("action").unwrap()).as_any().downcast_ref::<ListArray>().unwrap();
        for r in 0..b.num_rows() {
            assert!((ts_c.value(r) - read_frames[old_reader_rows].timestamp).abs() < 1e-9);
            assert_eq!(
                obs_c.value(r).as_primitive::<arrow::datatypes::Float32Type>().values(),
                read_frames[old_reader_rows].observation_state.as_slice()
            );
            assert_eq!(
                act_c.value(r).as_primitive::<arrow::datatypes::Float32Type>().values(),
                read_frames[old_reader_rows].action.as_slice()
            );
            old_reader_rows += 1;
        }
    }
    assert_eq!(old_reader_rows, 3);

    // Round-trip of the new telemetry columns preserves per-row and per-axis nulls identically.
    assert_eq!(read_frame_telemetry_from_parquet(&new_path).unwrap(), new_tele);

    // Writing without telemetry still writes all 8 columns with nulls for the 5 optional columns.
    let bare_path = dir.path().join("bare_ep.parquet");
    write_frames_to_parquet(&bare_path, &read_frames).unwrap();
    assert_exact_telemetry_schema(&bare_path);
    assert_eq!(
        read_frame_telemetry_from_parquet(&bare_path).unwrap(),
        vec![FrameTelemetry::default(); 3]
    );
}

#[test]
fn telemetry_parquet_error_paths_fail_closed() {
    let dir = tempfile::tempdir().unwrap();
    let frames = vec![
        RecordFrame {
            timestamp: 0.0,
            observation_state: vec![0.1, 0.2],
            action: vec![0.1, 0.2],
        },
        RecordFrame {
            timestamp: 0.02,
            observation_state: vec![0.2, 0.3],
            action: vec![0.2, 0.3],
        },
    ];
    // 1. Mismatched telemetry row count fails closed and creates no file.
    let bad_len_path = dir.path().join("mismatch.parquet");
    let err = write_frames_to_parquet_with_telemetry(
        &bad_len_path,
        &frames,
        Some(&[FrameTelemetry::default()]),
        None,
    )
    .unwrap_err();
    assert!(matches!(err, ParquetRecordingError::Corrupted(_)), "{err:?}");
    assert!(!bad_len_path.exists());

    // 2. Wrong Arrow column type on an optional telemetry column fails closed.
    let bad_type_path = dir.path().join("bad_type.parquet");
    let item_field = Arc::new(Field::new("item", DataType::Float32, true));
    let bad_schema = Arc::new(Schema::new(vec![
        Field::new("timestamp", DataType::Float64, false),
        Field::new("observation.state", DataType::List(item_field.clone()), false),
        Field::new("action", DataType::List(item_field.clone()), false),
        Field::new("release_seq", DataType::Int32, true),
    ]));
    let batch = RecordBatch::try_new(
        bad_schema.clone(),
        vec![
            Arc::new(Float64Array::from(vec![0.0])) as ArrayRef,
            Arc::new(ListArray::new(
                item_field.clone(),
                OffsetBuffer::from_lengths([1usize]),
                Arc::new(Float32Array::from(vec![0.0f32])),
                None,
            )),
            Arc::new(ListArray::new(
                item_field,
                OffsetBuffer::from_lengths([1usize]),
                Arc::new(Float32Array::from(vec![0.0f32])),
                None,
            )),
            Arc::new(Int32Array::from(vec![Some(1)])),
        ],
    )
    .unwrap();
    let mut w = ArrowWriter::try_new(File::create(&bad_type_path).unwrap(), bad_schema, None).unwrap();
    w.write(&batch).unwrap();
    w.close().unwrap();

    let err = read_frame_telemetry_from_parquet(&bad_type_path).unwrap_err();
    assert!(matches!(err, ParquetRecordingError::Corrupted(_)), "{err:?}");
    // Base-column reader ignores extra columns even when an unrelated column has another type.
    assert_eq!(read_frames_from_parquet(&bad_type_path).unwrap().len(), 1);
    // Verify Arrow column types directly on a valid file using UInt64/UInt32/UInt8 downcasts.
    let ok_path = dir.path().join("ok_types.parquet");
    write_frames_to_parquet(&ok_path, &frames).unwrap();
    let mut rdr = ParquetRecordBatchReaderBuilder::try_new(File::open(&ok_path).unwrap())
        .unwrap()
        .build()
        .unwrap();
    let b = rdr.next().unwrap().unwrap();
    assert!(b.column_by_name("release_seq").unwrap().as_any().downcast_ref::<UInt64Array>().is_some());
    assert!(b.column_by_name("out_submitted_mask").unwrap().as_any().downcast_ref::<UInt32Array>().is_some());
    assert!(b.column_by_name("out_disposition").unwrap().as_any().downcast_ref::<UInt8Array>().is_some());
}
