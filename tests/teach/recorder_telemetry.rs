//! Recorder timing telemetry tests (Task A5-v2a + FIX-SID F4):
//! - 7-column Parquet schema (`timestamp`, `observation.state`, `action`, `release_seq`, `fb_rx_t`,
//!   `fb_seq`, `cmd_submit_t`), all 4 timing columns optional/nullable.
//! - `cmd_submit_t` records the pre-submit monotonic timestamp before driver output submission so
//!   replies arriving before submit returns pair causally with the submitted command.
//! - Mock recordings (legacy + RT executor): strictly increasing `release_seq`, `fb_rx_t` and
//!   `fb_seq` null.
//! - Real `DamiaoArmDriver` correlator fixture: real host `fb_rx_t` (same monotonic clock as
//!   `timestamp`) and native per-frame `fb_seq`.
//! - Age-only driver fixture: `fb_rx_t` and `fb_seq` stay null (never reconstructed from ages).
//! - Legacy 3-column episodes remain readable and adoptable; older 3-column readers ignore new cols.

use std::collections::VecDeque;
use std::fs::File;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use arrow::array::{
    Array, ArrayRef, AsArray, Float32Array, Float64Array, Int32Array, ListArray, RecordBatch,
    UInt64Array,
};
use arrow::buffer::OffsetBuffer;
use arrow::datatypes::{DataType, Field, Schema};
use parquet::arrow::arrow_reader::ParquetRecordBatchReaderBuilder;
use parquet::arrow::ArrowWriter;

use armd::driver::{
    ArmDriver, ArmDriverError, DamiaoArmDriver, DriverCapabilities, EnableState, JointTarget,
};
use armd::model::JointState;
use armd::protocol::damiao::{self, DamiaoLimits};
use armd::recording::{
    read_frame_telemetry_from_parquet, read_frames_from_parquet, write_frames_to_parquet,
    write_frames_to_parquet_with_telemetry, EpisodeRecorder, EpisodeStore, FrameTelemetry,
    ParquetRecordingError, RecordFrame, RecorderSampleTelemetry,
};
use armd::rt_core::executor::{ExecutorConfig, PanicPolicy};
use armd::rt_core::mailbox::MAX_DOF;
use armd::rt_core::recorder::RecorderSample;
use armd::teach::{RecorderOwner, Stopped, Stopper};
use armd::transport::{CanFrame, CanTransport, TransportError};
use armd::{ArmConfig, ArmSupervisor};

const DT: f64 = 0.02;

fn test_config(dof: usize) -> ArmConfig {
    ArmConfig {
        dof,
        joint_names: (1..=dof).map(|i| format!("joint_{i}")).collect(),
        limits: (1..=dof)
            .map(|i| armd::JointLimit::new(format!("joint_{i}"), -2.0, 2.0, 2.0, 5.0))
            .collect(),
        home_positions: vec![0.0; dof],
        lease_timeout_ms: 600_000,
        ..Default::default()
    }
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
    let builder = ParquetRecordBatchReaderBuilder::try_new(File::open(path).unwrap()).unwrap();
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
        ("cmd_submit_t", &DataType::Float64, true),
    ];
    assert_eq!(fields, expected, "unexpected Parquet schema: {schema:#?}");
    schema
}

fn assert_legacy_three_column_schema(path: &std::path::Path) -> Arc<Schema> {
    let builder = ParquetRecordBatchReaderBuilder::try_new(File::open(path).unwrap()).unwrap();
    let schema = builder.schema().clone();
    let fields: Vec<(&str, &DataType, bool)> = schema
        .fields()
        .iter()
        .map(|f| (f.name().as_str(), f.data_type(), f.is_nullable()))
        .collect();
    let f32_list = DataType::List(Arc::new(Field::new("item", DataType::Float32, true)));
    let expected: Vec<(&str, &DataType, bool)> = vec![
        ("timestamp", &DataType::Float64, false),
        ("observation.state", &f32_list, false),
        ("action", &f32_list, false),
    ];
    assert_eq!(fields, expected, "expected 3-column Parquet schema: {schema:#?}");
    schema
}

#[test]
fn rt_recorder_sample_types_are_copy_and_bounded() {
    fn assert_copy<T: Copy>() {}
    assert_copy::<RecorderSampleTelemetry>();
    assert_copy::<RecorderSample>();
    const { assert!(MAX_DOF <= 8) };
    assert!(std::mem::size_of::<RecorderSampleTelemetry>() <= 256);
    assert!(std::mem::size_of::<RecorderSample>() <= 512);
}

#[tokio::test]
async fn mock_recording_emits_schema_increasing_release_seq_and_null_fb() {
    let tmp = tempfile::tempdir().unwrap();
    let sup = Arc::new(ArmSupervisor::new(test_config(6)));
    sup.set_episodes_dir(Some(tmp.path().to_path_buf())).await;

    sup.start_recording(None, None).await.unwrap();
    for _ in 0..7 {
        sup.tick(DT).await;
    }
    let sidecar = save_legacy(&sup).await;
    let pq_path = sup.episode_store().await.path_of(&sidecar.id).unwrap();

    let schema = assert_exact_telemetry_schema(&pq_path);
    let frames = read_frames_from_parquet(&pq_path).unwrap();
    let telemetry = read_frame_telemetry_from_parquet(&pq_path).unwrap();
    assert_eq!((frames.len(), telemetry.len()), (7, 7));

    for w in telemetry.windows(2) {
        assert!(w[1].release_seq.unwrap() > w[0].release_seq.unwrap());
    }
    assert!(telemetry.iter().all(|t| t.fb_rx_t.is_none() && t.fb_seq.is_none()));
    for (f, t) in frames.iter().zip(telemetry.iter()) {
        let cs = t.cmd_submit_t.expect("cmd_submit_t present");
        assert!(cs.is_finite() && cs >= 0.0 && cs <= f.timestamp + 1e-9, "cmd_submit_t={cs} > ts={}", f.timestamp);
    }

    eprintln!("=== MOCK PARQUET SCHEMA ===");
    for f in schema.fields() {
        eprintln!("  {}: {:?} (nullable={})", f.name(), f.data_type(), f.is_nullable());
    }
    eprintln!("=== MOCK PARQUET SAMPLE ROWS (5 rows) ===");
    for i in 0..5 {
        let (f, t) = (&frames[i], &telemetry[i]);
        eprintln!(
            "  row={i} ts={:.6} state_len={} action_len={} release_seq={:?} fb_rx_t={:?} fb_seq={:?}",
            f.timestamp, f.observation_state.len(), f.action.len(), t.release_seq, t.fb_rx_t, t.fb_seq
        );
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn mock_executor_recording_emits_telemetry_columns() {
    let tmp = tempfile::tempdir().unwrap();
    let sup = Arc::new(ArmSupervisor::new(test_config(6)));
    sup.set_episodes_dir(Some(tmp.path().to_path_buf())).await;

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
    let frames = read_frames_from_parquet(&pq_path).unwrap();
    let telemetry = read_frame_telemetry_from_parquet(&pq_path).unwrap();
    assert!(telemetry.len() >= 6);
    for w in telemetry.windows(2) {
        assert!(w[1].release_seq.unwrap() > w[0].release_seq.unwrap());
    }
    assert!(telemetry.iter().all(|t| t.fb_rx_t.is_none() && t.fb_seq.is_none()));
    for (f, t) in frames.iter().zip(telemetry.iter()) {
        let cs = t.cmd_submit_t.expect("cmd_submit_t present");
        assert!(cs.is_finite() && cs >= 0.0 && cs <= f.timestamp + 1e-9, "cmd_submit_t={cs} > ts={}", f.timestamp);
    }
}

/// Minimal in-memory CAN bus answering Damiao refresh/command frames with real encoded feedback
/// stamped with host `Instant::now()`.
#[derive(Clone)]
struct FakeDamiaoCanBus {
    ids: Vec<u16>,
    limits: DamiaoLimits,
    rx: Arc<Mutex<VecDeque<(CanFrame, Option<Instant>)>>>,
}

impl FakeDamiaoCanBus {
    fn new(ids: Vec<u16>, limits: DamiaoLimits) -> Self {
        Self { ids, limits, rx: Arc::new(Mutex::new(VecDeque::with_capacity(64))) }
    }

    fn push_reply(&self, id: u16, q: f32) {
        let l = self.limits;
        let p = damiao::float_to_uint(q, l.p_min, l.p_max, 16);
        let v = damiao::float_to_uint(0.0, l.v_min, l.v_max, 12);
        let t = damiao::float_to_uint(0.0, l.t_min, l.t_max, 12);
        let data = [
            (id as u8) & 0x0f,
            (p >> 8) as u8, p as u8,
            (v >> 4) as u8,
            (((v & 0x0f) << 4) | ((t >> 8) & 0x0f)) as u8,
            t as u8,
            30, 30,
        ];
        self.rx
            .lock()
            .unwrap()
            .push_back((CanFrame::new_standard(0x10 + id, &data).unwrap(), Some(Instant::now())));
    }
}

impl CanTransport for FakeDamiaoCanBus {
    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
        let id = frame.id as u16;
        if id == 0x7FF && frame.data[2] == 0xCC {
            let mid = u16::from_le_bytes([frame.data[0], frame.data[1]]);
            if self.ids.contains(&mid) {
                self.push_reply(mid, 0.1 * f32::from(mid));
            }
        }
        Ok(())
    }
    fn receive(&mut self) -> Result<CanFrame, TransportError> {
        self.rx.lock().unwrap().pop_front().map(|(f, _)| f).ok_or(TransportError::WouldBlock)
    }
    fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
        self.rx.lock().unwrap().pop_front().ok_or(TransportError::WouldBlock)
    }
    fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
}

#[tokio::test]
async fn damiao_correlator_recording_captures_real_fb_rx_t_and_fb_seq() {
    let tmp = tempfile::tempdir().unwrap();
    let limits = DamiaoLimits::symmetric(12.5, 10.0, 28.0);
    let bus = FakeDamiaoCanBus::new(vec![1, 2], limits);
    // Seed initial Damiao feedback replies so tick 0 has real correlator rx_at + feedback_seq.
    bus.push_reply(1, 0.1);
    bus.push_reply(2, 0.2);
    let drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2])
        .with_limits(limits);
    let sup = Arc::new(ArmSupervisor::new(test_config(2)).with_driver(Box::new(drv)));
    sup.set_episodes_dir(Some(tmp.path().to_path_buf())).await;

    sup.start_recording(None, None).await.unwrap();
    sup.tick(DT).await;
    sup.tick(DT).await;
    // Deliver a fresh host-timestamped CAN reply on both axes before tick 2.
    std::thread::sleep(Duration::from_millis(2));
    bus.push_reply(1, 0.15);
    bus.push_reply(2, 0.25);
    sup.tick(DT).await;
    sup.tick(DT).await;
    let sidecar = save_legacy(&sup).await;
    let pq_path = sup.episode_store().await.path_of(&sidecar.id).unwrap();

    assert_exact_telemetry_schema(&pq_path);
    let frames = read_frames_from_parquet(&pq_path).unwrap();
    let tele = read_frame_telemetry_from_parquet(&pq_path).unwrap();
    assert_eq!((frames.len(), tele.len()), (4, 4));

    for w in tele.windows(2) {
        assert!(w[1].release_seq.unwrap() > w[0].release_seq.unwrap());
    }
    for (i, (f, t)) in frames.iter().zip(tele.iter()).enumerate() {
        let rx = t.fb_rx_t.as_ref().unwrap_or_else(|| panic!("row {i} missing Damiao fb_rx_t"));
        assert_eq!(rx.len(), 2);
        for (j, v) in rx.iter().enumerate() {
            let rx_s = v.expect("Damiao axis rx_at present");
            assert!(
                rx_s.is_finite() && (f.timestamp - rx_s).abs() < 1.0,
                "row {i} axis {j}: fb_rx_t={rx_s} must share start_time clock with timestamp={}",
                f.timestamp
            );
        }
        let seq = t.fb_seq.as_ref().unwrap_or_else(|| panic!("row {i} missing Damiao fb_seq"));
        assert_eq!(seq.len(), 2);
        assert!(seq.iter().all(|s| s.is_some_and(|v| v >= 1)));
    }
    let first_seq = tele.first().unwrap().fb_seq.as_ref().unwrap()[0].unwrap();
    let last_seq = tele.last().unwrap().fb_seq.as_ref().unwrap()[0].unwrap();
    assert!(last_seq > first_seq, "Damiao fb_seq must advance across refreshes ({first_seq} -> {last_seq})");
}

/// Driver exposing ONLY `feedback_ages` (default `feedback_instants` reconstructs from ages,
/// while `feedback_receive_instants` and `feedback_seqs` remain empty).
struct AgeOnlyDriver(usize);

impl ArmDriver for AgeOnlyDriver {
    fn capabilities(&self) -> DriverCapabilities { DriverCapabilities::default() }
    fn enable_state(&self) -> EnableState { EnableState::Disabled }
    fn is_feedback_valid(&self) -> bool { true }
    fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(Duration::from_millis(5)); self.0] }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        Ok(vec![JointState::default(); self.0])
    }
    fn write_joint_targets(&mut self, _targets: &[JointTarget]) -> Result<(), ArmDriverError> { Ok(()) }
    fn set_torque(&mut self, _enabled: bool) -> Result<(), ArmDriverError> { Ok(()) }
}

#[tokio::test]
async fn age_only_driver_leaves_fb_rx_t_and_fb_seq_null() {
    let tmp = tempfile::tempdir().unwrap();
    let sup = Arc::new(ArmSupervisor::new(test_config(2)).with_driver(Box::new(AgeOnlyDriver(2))));
    sup.set_episodes_dir(Some(tmp.path().to_path_buf())).await;

    sup.start_recording(None, None).await.unwrap();
    for _ in 0..3 {
        sup.tick(DT).await;
    }
    let sidecar = save_legacy(&sup).await;
    let pq_path = sup.episode_store().await.path_of(&sidecar.id).unwrap();

    let tele = read_frame_telemetry_from_parquet(&pq_path).unwrap();
    assert_eq!(tele.len(), 3);
    for w in tele.windows(2) {
        assert!(w[1].release_seq.unwrap() > w[0].release_seq.unwrap());
    }
    assert!(tele.iter().all(|t| t.fb_rx_t.is_none()), "must never reconstruct fb_rx_t from ages");
    assert!(tele.iter().all(|t| t.fb_seq.is_none()), "must leave fb_seq null without native driver seqs");
}

#[test]
fn old_three_column_episodes_and_older_readers_remain_compatible() {
    let dir = tempfile::tempdir().unwrap();
    let legacy_path = dir.path().join("legacy_ep.parquet");
    let item_field = Arc::new(Field::new("item", DataType::Float32, true));
    let legacy_schema = Arc::new(Schema::new(vec![
        Field::new("timestamp", DataType::Float64, false),
        Field::new("observation.state", DataType::List(item_field.clone()), false),
        Field::new("action", DataType::List(item_field.clone()), false),
    ]));
    let batch = RecordBatch::try_new(
        legacy_schema.clone(),
        vec![
            Arc::new(Float64Array::from(vec![0.0, 0.02, 0.04])) as ArrayRef,
            Arc::new(ListArray::new(
                item_field.clone(),
                OffsetBuffer::from_lengths([2usize, 2, 2]),
                Arc::new(Float32Array::from(vec![0.1f32, 0.2, 0.3, 0.4, 0.5, 0.6])),
                None,
            )),
            Arc::new(ListArray::new(
                item_field,
                OffsetBuffer::from_lengths([2usize, 2, 2]),
                Arc::new(Float32Array::from(vec![0.15f32, 0.25, 0.35, 0.45, 0.55, 0.65])),
                None,
            )),
        ],
    )
    .unwrap();
    let mut writer = ArrowWriter::try_new(File::create(&legacy_path).unwrap(), legacy_schema, None).unwrap();
    writer.write(&batch).unwrap();
    writer.close().unwrap();

    let read_frames = read_frames_from_parquet(&legacy_path).unwrap();
    assert_eq!(read_frames.len(), 3);
    assert_eq!(read_frame_telemetry_from_parquet(&legacy_path).unwrap(), vec![FrameTelemetry::default(); 3]);

    let store = EpisodeStore::new(Some(dir.path().to_path_buf()));
    let report = store.load(&[0.0, 0.0], &["j1".into(), "j2".into()], Some("test"), 50.0).unwrap();
    assert_eq!(report.legacy_adopted, vec!["legacy_ep"]);

    // New 7-column file read by a strict 3-column-only reader (`rebot-dataset` equivalent).
    let new_path = dir.path().join("new_ep.parquet");
    let new_tele = vec![
        FrameTelemetry { release_seq: Some(10), fb_rx_t: Some(vec![Some(0.001), None]), fb_seq: Some(vec![Some(5), None]), cmd_submit_t: Some(0.000) },
        FrameTelemetry { release_seq: Some(11), fb_rx_t: None, fb_seq: None, cmd_submit_t: None },
        FrameTelemetry { release_seq: Some(12), fb_rx_t: Some(vec![Some(0.041), Some(0.042)]), fb_seq: Some(vec![Some(6), Some(7)]), cmd_submit_t: Some(0.039) },
    ];
    write_frames_to_parquet_with_telemetry(&new_path, &read_frames, Some(&new_tele), None).unwrap();
    assert_eq!(read_frame_telemetry_from_parquet(&new_path).unwrap(), new_tele);

    let reader = ParquetRecordBatchReaderBuilder::try_new(File::open(&new_path).unwrap()).unwrap().build().unwrap();
    let mut rows = 0usize;
    for b in reader {
        let b = b.unwrap();
        let s = b.schema();
        let ts_c = b.column(s.index_of("timestamp").unwrap()).as_any().downcast_ref::<Float64Array>().unwrap();
        let obs_c = b.column(s.index_of("observation.state").unwrap()).as_any().downcast_ref::<ListArray>().unwrap();
        let act_c = b.column(s.index_of("action").unwrap()).as_any().downcast_ref::<ListArray>().unwrap();
        for r in 0..b.num_rows() {
            assert!((ts_c.value(r) - read_frames[rows].timestamp).abs() < 1e-9);
            assert_eq!(obs_c.value(r).as_primitive::<arrow::datatypes::Float32Type>().values(), read_frames[rows].observation_state.as_slice());
            assert_eq!(act_c.value(r).as_primitive::<arrow::datatypes::Float32Type>().values(), read_frames[rows].action.as_slice());
            rows += 1;
        }
    }
    assert_eq!(rows, 3);

    let bare_path = dir.path().join("bare_ep.parquet");
    write_frames_to_parquet(&bare_path, &read_frames).unwrap();
    assert_legacy_three_column_schema(&bare_path);
    assert_eq!(read_frame_telemetry_from_parquet(&bare_path).unwrap(), vec![FrameTelemetry::default(); 3]);

    // All-null telemetry rows must also write only the original 3 columns (e.g. re-export / legacy path).
    let all_null_path = dir.path().join("all_null_ep.parquet");
    write_frames_to_parquet_with_telemetry(
        &all_null_path,
        &read_frames,
        Some(&vec![FrameTelemetry::default(); 3]),
        None,
    )
    .unwrap();
    assert_legacy_three_column_schema(&all_null_path);
    assert_eq!(read_frame_telemetry_from_parquet(&all_null_path).unwrap(), vec![FrameTelemetry::default(); 3]);

    // Direct legacy EpisodeRecorder writes no telemetry and preserves the 3-column schema.
    let direct_path = dir.path().join("direct_legacy.parquet");
    let mut rec = EpisodeRecorder::new();
    rec.start(Some("direct_legacy".into()), Some(direct_path.clone())).unwrap();
    for f in &read_frames {
        rec.append_frame(f.clone());
    }
    rec.save().unwrap();
    assert_legacy_three_column_schema(&direct_path);
    assert_eq!(read_frame_telemetry_from_parquet(&direct_path).unwrap(), vec![FrameTelemetry::default(); 3]);
}

#[test]
fn telemetry_parquet_error_paths_fail_closed() {
    let dir = tempfile::tempdir().unwrap();
    let frames = vec![
        RecordFrame { timestamp: 0.0, observation_state: vec![0.1, 0.2], action: vec![0.1, 0.2] },
        RecordFrame { timestamp: 0.02, observation_state: vec![0.2, 0.3], action: vec![0.2, 0.3] },
    ];
    let bad_len_path = dir.path().join("mismatch.parquet");
    let err = write_frames_to_parquet_with_telemetry(&bad_len_path, &frames, Some(&[FrameTelemetry::default()]), None).unwrap_err();
    assert!(matches!(err, ParquetRecordingError::Corrupted(_)), "{err:?}");
    assert!(!bad_len_path.exists());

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
            Arc::new(ListArray::new(item_field.clone(), OffsetBuffer::from_lengths([1usize]), Arc::new(Float32Array::from(vec![0.0f32])), None)),
            Arc::new(ListArray::new(item_field, OffsetBuffer::from_lengths([1usize]), Arc::new(Float32Array::from(vec![0.0f32])), None)),
            Arc::new(Int32Array::from(vec![Some(1)])),
        ],
    )
    .unwrap();
    let mut w = ArrowWriter::try_new(File::create(&bad_type_path).unwrap(), bad_schema, None).unwrap();
    w.write(&batch).unwrap();
    w.close().unwrap();

    assert!(matches!(read_frame_telemetry_from_parquet(&bad_type_path), Err(ParquetRecordingError::Corrupted(_))));
    // Base-column reader ignores extra columns even when an unrelated column has another type.
    assert_eq!(read_frames_from_parquet(&bad_type_path).unwrap().len(), 1);

    let ok_path = dir.path().join("ok_types.parquet");
    let ok_tele = vec![
        FrameTelemetry { release_seq: Some(1), ..Default::default() },
        FrameTelemetry { release_seq: Some(2), ..Default::default() },
    ];
    write_frames_to_parquet_with_telemetry(&ok_path, &frames, Some(&ok_tele), None).unwrap();
    let mut rdr = ParquetRecordBatchReaderBuilder::try_new(File::open(&ok_path).unwrap()).unwrap().build().unwrap();
    let b = rdr.next().unwrap().unwrap();
    assert!(b.column_by_name("release_seq").unwrap().as_any().downcast_ref::<UInt64Array>().is_some());
    assert!(b.column_by_name("cmd_submit_t").unwrap().as_any().downcast_ref::<Float64Array>().is_some());
}

/// Driver whose `write_joint_targets` blocks 6 ms while recording a reply RX instant 2 ms after
/// write entry, matching a real bus where a motor reply arrives before the multi-motor write loop
/// returns.
struct SlowWriteDriver {
    last_rx: Option<Instant>,
    seq: u64,
}

impl ArmDriver for SlowWriteDriver {
    fn capabilities(&self) -> DriverCapabilities { DriverCapabilities::default() }
    fn enable_state(&self) -> EnableState { EnableState::Enabled }
    fn is_feedback_valid(&self) -> bool { true }
    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        vec![self.last_rx.map(|t| t.elapsed()); 2]
    }
    fn feedback_receive_instants(&self) -> Vec<Option<Instant>> {
        vec![self.last_rx; 2]
    }
    fn feedback_seqs(&self) -> Vec<u64> {
        vec![self.seq; 2]
    }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        if self.last_rx.is_none() {
            self.last_rx = Some(Instant::now());
            self.seq = 1;
        }
        Ok(vec![JointState::default(); 2])
    }
    fn write_joint_targets(&mut self, _targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        std::thread::sleep(Duration::from_millis(2));
        self.last_rx = Some(Instant::now());
        self.seq += 1;
        std::thread::sleep(Duration::from_millis(4));
        Ok(())
    }
    fn set_torque(&mut self, _enabled: bool) -> Result<(), ArmDriverError> { Ok(()) }
}

#[tokio::test]
async fn slow_driver_write_separates_pre_submit_cmd_submit_t_from_post_output_timestamp() {
    let tmp = tempfile::tempdir().unwrap();
    let sup = Arc::new(
        ArmSupervisor::new(test_config(2))
            .with_driver(Box::new(SlowWriteDriver { last_rx: None, seq: 0 })),
    );
    sup.set_episodes_dir(Some(tmp.path().to_path_buf())).await;
    sup.tick(DT).await;
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();

    sup.start_recording(None, None).await.unwrap();
    for _ in 0..3 {
        sup.tick(DT).await;
    }
    let sidecar = save_legacy(&sup).await;
    let pq_path = sup.episode_store().await.path_of(&sidecar.id).unwrap();

    let frames = read_frames_from_parquet(&pq_path).unwrap();
    let tele = read_frame_telemetry_from_parquet(&pq_path).unwrap();
    assert_eq!((frames.len(), tele.len()), (3, 3));

    // On row 1: pre-submit `cmd_submit_t` happened BEFORE the 6 ms write; row 2's `fb_rx_t`
    // arrived 2 ms into row 1's write, BEFORE row 1's post-output `timestamp` (+6 ms).
    let submit_1 = tele[1].cmd_submit_t.expect("row 1 cmd_submit_t");
    let return_1 = frames[1].timestamp;
    let rx_2 = tele[2].fb_rx_t.as_ref().unwrap()[0].expect("row 2 fb_rx_t");
    assert!(
        submit_1 < rx_2 && rx_2 < return_1,
        "expected submit_1 ({submit_1:.6}) < rx_2 ({rx_2:.6}) < return_1 ({return_1:.6})"
    );
}
