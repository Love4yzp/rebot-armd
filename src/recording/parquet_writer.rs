use std::fs::File;
use std::path::Path;
use std::sync::Arc;
use arrow::array::{
    Array, ArrayRef, AsArray, Float32Array, Float64Array, ListArray, RecordBatch, UInt32Array,
    UInt64Array, UInt8Array,
};
use arrow::buffer::{NullBuffer, OffsetBuffer};
use arrow::datatypes::{DataType, Field, Schema};
use parquet::arrow::arrow_reader::ParquetRecordBatchReaderBuilder;
use parquet::arrow::ArrowWriter;
use serde::{Deserialize, Serialize};
use thiserror::Error;
use super::episode::RecordFrame;
use super::telemetry::FrameTelemetry;

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
pub struct EpisodeMetadata {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub profile_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub arm_dof: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gripper_joint: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub joint_names: Option<Vec<String>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_config_digest: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub has_gripper_motion: Option<bool>,
}

#[derive(Debug, Error)]
pub enum ParquetRecordingError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),

    #[error("Arrow error: {0}")]
    Arrow(#[from] arrow::error::ArrowError),

    #[error("Parquet error: {0}")]
    Parquet(#[from] parquet::errors::ParquetError),

    #[error("Empty frames: cannot write parquet file without data")]
    EmptyFrames,

    #[error("Corrupted parquet format: {0}")]
    Corrupted(String),
}

/// Parquet key-value metadata of an [`EpisodeMetadata`].
fn metadata_kv(meta: Option<&EpisodeMetadata>) -> std::collections::HashMap<String, String> {
    let mut metadata = std::collections::HashMap::new();
    if let Some(m) = meta {
        if let Some(ref pid) = m.profile_id {
            metadata.insert("profile_id".into(), pid.clone());
        }
        if let Some(ad) = m.arm_dof {
            metadata.insert("arm_dof".into(), ad.to_string());
        }
        if let Some(gj) = m.gripper_joint {
            metadata.insert("gripper_joint".into(), gj.to_string());
        }
        if let Some(ref jn) = m.joint_names {
            if let Ok(s) = serde_json::to_string(jn) {
                metadata.insert("joint_names".into(), s);
            }
        }
        if let Some(ref tid) = m.tool_id {
            metadata.insert("tool_id".into(), tid.clone());
        }
        if let Some(ref tdig) = m.tool_config_digest {
            metadata.insert("tool_config_digest".into(), tdig.clone());
        }
        if let Some(gm) = m.has_gripper_motion {
            metadata.insert("has_gripper_motion".into(), gm.to_string());
        }
    }
    metadata
}

/// Create the canonical LeRobot parquet Arrow schema with optional metadata
pub fn lerobot_arrow_schema_with_meta(meta: Option<&EpisodeMetadata>) -> Arc<Schema> {
    schema_with_kv(metadata_kv(meta))
}

fn schema_with_kv(metadata: std::collections::HashMap<String, String>) -> Arc<Schema> {
    Arc::new(Schema::new_with_metadata(
        vec![
            Field::new("timestamp", DataType::Float64, false),
            Field::new(
                "observation.state",
                DataType::List(Arc::new(Field::new("item", DataType::Float32, true))),
                false,
            ),
            Field::new(
                "action",
                DataType::List(Arc::new(Field::new("item", DataType::Float32, true))),
                false,
            ),
            Field::new("release_seq", DataType::UInt64, true),
            Field::new(
                "fb_rx_t",
                DataType::List(Arc::new(Field::new("item", DataType::Float64, true))),
                true,
            ),
            Field::new(
                "fb_seq",
                DataType::List(Arc::new(Field::new("item", DataType::UInt64, true))),
                true,
            ),
            Field::new("out_submitted_mask", DataType::UInt32, true),
            Field::new("out_disposition", DataType::UInt8, true),
        ],
        metadata,
    ))
}

/// Create the canonical LeRobot parquet Arrow schema
pub fn lerobot_arrow_schema() -> Arc<Schema> {
    lerobot_arrow_schema_with_meta(None)
}

/// Write a list of RecordFrames to a Parquet file following the LeRobot specification, with optional metadata
pub fn write_frames_to_parquet_with_meta(
    path: &Path,
    frames: &[RecordFrame],
    meta: Option<&EpisodeMetadata>,
) -> Result<(), ParquetRecordingError> {
    write_frames_to_parquet_with_telemetry(path, frames, None, meta)
}

/// Write RecordFrames and optional per-row timing telemetry to a Parquet file, with optional metadata.
pub fn write_frames_to_parquet_with_telemetry(
    path: &Path,
    frames: &[RecordFrame],
    telemetry: Option<&[FrameTelemetry]>,
    meta: Option<&EpisodeMetadata>,
) -> Result<(), ParquetRecordingError> {
    write_parquet_kv(path, frames, telemetry, metadata_kv(meta))?;

    if let Some(m) = meta {
        let meta_path = path.with_extension("meta.json");
        let tmp_meta_path = path.with_extension("meta.json.tmp");
        if let Ok(text) = serde_json::to_string_pretty(m) {
            if let Err(e) = std::fs::write(&tmp_meta_path, text) {
                tracing::warn!("Failed to write temporary metadata file {}: {e}", tmp_meta_path.display());
            } else if let Err(e) = std::fs::rename(&tmp_meta_path, &meta_path) {
                tracing::warn!("Failed to rename {} to {}: {e}", tmp_meta_path.display(), meta_path.display());
            }
        }
    }

    Ok(())
}

/// Episode file of the episode store: the LeRobot columns with `meta` and `extra` as
/// key-value metadata, written to `<path>.tmp` and renamed (no `.meta.json` file).
pub fn write_episode_parquet(path: &Path, frames: &[RecordFrame], meta: Option<&EpisodeMetadata>, extra: &[(&str, String)]) -> Result<(), ParquetRecordingError> {
    write_episode_parquet_with_telemetry(path, frames, None, meta, extra)
}

/// Same as [`write_episode_parquet`], additionally populating the optional timing telemetry columns.
pub fn write_episode_parquet_with_telemetry(
    path: &Path,
    frames: &[RecordFrame],
    telemetry: Option<&[FrameTelemetry]>,
    meta: Option<&EpisodeMetadata>,
    extra: &[(&str, String)],
) -> Result<(), ParquetRecordingError> {
    let mut kv = metadata_kv(meta);
    for (k, v) in extra { kv.insert((*k).to_string(), v.clone()); }
    write_parquet_kv(path, frames, telemetry, kv)
}

/// Key-value metadata of a parquet file (footer only; the rows are not read).
pub fn read_parquet_kv(path: &Path) -> Result<std::collections::HashMap<String, String>, ParquetRecordingError> {
    let file = File::open(path)?;
    let builder = ParquetRecordBatchReaderBuilder::try_new(file)?;
    Ok(builder.schema().metadata().iter().map(|(k, v)| (k.clone(), v.clone())).collect())
}

/// Key-value metadata of an in-memory parquet payload (footer only; rows are not decoded).
pub fn read_parquet_kv_from_bytes(bytes: axum::body::Bytes) -> Result<std::collections::HashMap<String, String>, ParquetRecordingError> {
    let builder = ParquetRecordBatchReaderBuilder::try_new(bytes)?;
    Ok(builder.schema().metadata().iter().map(|(k, v)| (k.clone(), v.clone())).collect())
}

fn write_parquet_kv(
    path: &Path,
    frames: &[RecordFrame],
    telemetry: Option<&[FrameTelemetry]>,
    kv: std::collections::HashMap<String, String>,
) -> Result<(), ParquetRecordingError> {
    if frames.is_empty() {
        return Err(ParquetRecordingError::EmptyFrames);
    }
    if let Some(t) = telemetry {
        if t.len() != frames.len() {
            return Err(ParquetRecordingError::Corrupted(format!(
                "telemetry row count ({}) does not match frame count ({})",
                t.len(),
                frames.len()
            )));
        }
    }

    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)?;
    }

    let schema = schema_with_kv(kv);
    let num_rows = frames.len();

    // 1. Timestamps
    let timestamps_vec: Vec<f64> = frames.iter().map(|f| f.timestamp).collect();
    let timestamps_arr: ArrayRef = Arc::new(Float64Array::from(timestamps_vec));

    // 2. observation.state
    let mut obs_flat: Vec<f32> = Vec::new();
    let mut obs_lengths: Vec<usize> = Vec::with_capacity(num_rows);
    for frame in frames {
        obs_lengths.push(frame.observation_state.len());
        obs_flat.extend_from_slice(&frame.observation_state);
    }
    let obs_offsets = OffsetBuffer::from_lengths(obs_lengths);
    let item_field = Arc::new(Field::new("item", DataType::Float32, true));
    let obs_list_arr: ArrayRef = Arc::new(ListArray::new(
        item_field.clone(),
        obs_offsets,
        Arc::new(Float32Array::from(obs_flat)),
        None,
    ));

    // 3. action
    let mut act_flat: Vec<f32> = Vec::new();
    let mut act_lengths: Vec<usize> = Vec::with_capacity(num_rows);
    for frame in frames {
        act_lengths.push(frame.action.len());
        act_flat.extend_from_slice(&frame.action);
    }
    let act_offsets = OffsetBuffer::from_lengths(act_lengths);
    let act_list_arr: ArrayRef = Arc::new(ListArray::new(
        item_field,
        act_offsets,
        Arc::new(Float32Array::from(act_flat)),
        None,
    ));

    // 4-8. Optional nullable timing telemetry columns
    let release_seq_arr: ArrayRef = Arc::new(UInt64Array::from_iter(
        (0..num_rows).map(|i| telemetry.and_then(|t| t[i].release_seq)),
    ));

    let mut fb_rx_flat: Vec<Option<f64>> = Vec::new();
    let mut fb_rx_lengths: Vec<usize> = Vec::with_capacity(num_rows);
    let mut fb_rx_valid: Vec<bool> = Vec::with_capacity(num_rows);
    for i in 0..num_rows {
        match telemetry.and_then(|t| t[i].fb_rx_t.as_ref()) {
            Some(vals) => {
                fb_rx_valid.push(true);
                fb_rx_lengths.push(vals.len());
                fb_rx_flat.extend_from_slice(vals);
            }
            None => {
                fb_rx_valid.push(false);
                fb_rx_lengths.push(0);
            }
        }
    }
    let fb_rx_nulls = fb_rx_valid.iter().any(|&v| !v).then(|| NullBuffer::from(fb_rx_valid));
    let fb_rx_list_arr: ArrayRef = Arc::new(ListArray::new(
        Arc::new(Field::new("item", DataType::Float64, true)),
        OffsetBuffer::from_lengths(fb_rx_lengths),
        Arc::new(Float64Array::from(fb_rx_flat)),
        fb_rx_nulls,
    ));

    let mut fb_seq_flat: Vec<Option<u64>> = Vec::new();
    let mut fb_seq_lengths: Vec<usize> = Vec::with_capacity(num_rows);
    let mut fb_seq_valid: Vec<bool> = Vec::with_capacity(num_rows);
    for i in 0..num_rows {
        match telemetry.and_then(|t| t[i].fb_seq.as_ref()) {
            Some(vals) => {
                fb_seq_valid.push(true);
                fb_seq_lengths.push(vals.len());
                fb_seq_flat.extend_from_slice(vals);
            }
            None => {
                fb_seq_valid.push(false);
                fb_seq_lengths.push(0);
            }
        }
    }
    let fb_seq_nulls = fb_seq_valid.iter().any(|&v| !v).then(|| NullBuffer::from(fb_seq_valid));
    let fb_seq_list_arr: ArrayRef = Arc::new(ListArray::new(
        Arc::new(Field::new("item", DataType::UInt64, true)),
        OffsetBuffer::from_lengths(fb_seq_lengths),
        Arc::new(UInt64Array::from(fb_seq_flat)),
        fb_seq_nulls,
    ));

    let out_mask_arr: ArrayRef = Arc::new(UInt32Array::from_iter(
        (0..num_rows).map(|i| telemetry.and_then(|t| t[i].out_submitted_mask)),
    ));
    let out_disp_arr: ArrayRef = Arc::new(UInt8Array::from_iter(
        (0..num_rows).map(|i| telemetry.and_then(|t| t[i].out_disposition)),
    ));

    let batch = RecordBatch::try_new(
        schema.clone(),
        vec![
            timestamps_arr,
            obs_list_arr,
            act_list_arr,
            release_seq_arr,
            fb_rx_list_arr,
            fb_seq_list_arr,
            out_mask_arr,
            out_disp_arr,
        ],
    )?;

    let tmp_path = path.with_extension("parquet.tmp");
    let file = File::create(&tmp_path)?;
    let mut writer = ArrowWriter::try_new(file, schema, None)?;
    writer.write(&batch)?;
    // flushed to the disk before the rename, so a power loss leaves the old name or a whole file
    writer.into_inner()?.sync_all()?;
    if let Err(e) = std::fs::rename(&tmp_path, path) {
        let _ = std::fs::remove_file(&tmp_path);
        return Err(e.into());
    }
    Ok(())
}

/// Write a list of RecordFrames to a Parquet file following the LeRobot specification
pub fn write_frames_to_parquet(path: &Path, frames: &[RecordFrame]) -> Result<(), ParquetRecordingError> {
    write_frames_to_parquet_with_meta(path, frames, None)
}

/// Read back metadata from sidecar <id>.meta.json, Parquet schema metadata, or dir meta.json fallback
pub fn read_metadata_from_parquet(path: &Path) -> Result<Option<EpisodeMetadata>, ParquetRecordingError> {
    let meta_path = path.with_extension("meta.json");
    let mut meta: Option<EpisodeMetadata> = if meta_path.exists() {
        let data = std::fs::read_to_string(&meta_path)?;
        let m = serde_json::from_str::<EpisodeMetadata>(&data)
            .map_err(|e| ParquetRecordingError::Corrupted(format!("Failed to parse sidecar {}: {e}", meta_path.display())))?;
        Some(m)
    } else {
        None
    };

    let needs_fallback = match &meta {
        Some(m) => m.profile_id.is_none() || m.arm_dof.is_none() || m.gripper_joint.is_none() || m.joint_names.is_none(),
        None => true,
    };

    if needs_fallback && path.exists() {
        if let Ok(file) = File::open(path) {
            if let Ok(builder) = ParquetRecordBatchReaderBuilder::try_new(file) {
                let meta_map = builder.schema().metadata();
                let m = meta.get_or_insert_with(EpisodeMetadata::default);
                if m.profile_id.is_none() {
                    if let Some(pid_str) = meta_map.get("profile_id") {
                        m.profile_id = Some(pid_str.clone());
                    }
                }
                if m.arm_dof.is_none() {
                    if let Some(ad_str) = meta_map.get("arm_dof") {
                        if let Ok(ad) = ad_str.parse::<usize>() {
                            m.arm_dof = Some(ad);
                        }
                    }
                }
                if m.gripper_joint.is_none() {
                    if let Some(gj_str) = meta_map.get("gripper_joint") {
                        if let Ok(gj) = gj_str.parse::<usize>() {
                            m.gripper_joint = Some(gj);
                        }
                    }
                }
                if m.joint_names.is_none() {
                    if let Some(jn_str) = meta_map.get("joint_names") {
                        if let Ok(jn) = serde_json::from_str::<Vec<String>>(jn_str) {
                            m.joint_names = Some(jn);
                        }
                    }
                }
                if m.tool_id.is_none() {
                    if let Some(tid) = meta_map.get("tool_id") {
                        m.tool_id = Some(tid.clone());
                    }
                }
                if m.tool_config_digest.is_none() {
                    if let Some(tdig) = meta_map.get("tool_config_digest") {
                        m.tool_config_digest = Some(tdig.clone());
                    }
                }
                if m.has_gripper_motion.is_none() {
                    if let Some(gm) = meta_map.get("has_gripper_motion").and_then(|s| s.parse::<bool>().ok()) {
                        m.has_gripper_motion = Some(gm);
                    }
                }
            }
        }
    }

    if let Some(m) = meta {
        if m.profile_id.is_some() || m.arm_dof.is_some() || m.gripper_joint.is_some() || m.joint_names.is_some() {
            return Ok(Some(m));
        }
    }

    let dir_meta = path.with_file_name("meta.json");
    if dir_meta.exists() {
        match std::fs::read_to_string(&dir_meta) {
            Ok(data) => match serde_json::from_str::<EpisodeMetadata>(&data) {
                Ok(m) => return Ok(Some(m)),
                Err(e) => {
                    tracing::warn!("Failed to parse dir metadata {}: {e}", dir_meta.display());
                }
            },
            Err(e) => {
                tracing::warn!("Failed to read dir metadata {}: {e}", dir_meta.display());
            }
        }
    }

    Ok(None)
}

/// Read back frames from a LeRobot Parquet file for verification
pub fn read_frames_from_parquet(path: &Path) -> Result<Vec<RecordFrame>, ParquetRecordingError> {
    read_frames_from(File::open(path)?)
}

/// Frames of an episode parquet held in memory (import).
pub fn read_frames_from_bytes(bytes: axum::body::Bytes) -> Result<Vec<RecordFrame>, ParquetRecordingError> {
    read_frames_from(bytes)
}

/// Read optional timing telemetry rows from a Parquet file (returns all-`None` rows when the
/// optional columns are absent, as in older 3-column episodes).
pub fn read_frame_telemetry_from_parquet(path: &Path) -> Result<Vec<FrameTelemetry>, ParquetRecordingError> {
    read_frames_and_telemetry_from(File::open(path)?).map(|(_, t)| t)
}

/// Read optional timing telemetry rows from an in-memory Parquet payload.
pub fn read_frame_telemetry_from_bytes(bytes: axum::body::Bytes) -> Result<Vec<FrameTelemetry>, ParquetRecordingError> {
    read_frames_and_telemetry_from(bytes).map(|(_, t)| t)
}

/// Read both frames and optional timing telemetry (returning `None` telemetry when no row carries
/// any timing telemetry values) from an in-memory Parquet payload.
pub fn read_frames_and_telemetry_from_bytes(
    bytes: axum::body::Bytes,
) -> Result<(Vec<RecordFrame>, Option<Vec<FrameTelemetry>>), ParquetRecordingError> {
    let (frames, telemetry) = read_frames_and_telemetry_from(bytes)?;
    let any = telemetry.iter().any(FrameTelemetry::has_any);
    Ok((frames, any.then_some(telemetry)))
}

/// Columns `timestamp` (float64), `observation.state` and `action` (list<float32>), by name
/// (else positions 0, 1, 2). Any other type is [`ParquetRecordingError::Corrupted`].
fn read_frames_from<R: parquet::file::reader::ChunkReader + 'static>(input: R) -> Result<Vec<RecordFrame>, ParquetRecordingError> {
    read_frames_and_telemetry_from(input).map(|(f, _)| f)
}

fn read_frames_and_telemetry_from<R: parquet::file::reader::ChunkReader + 'static>(
    input: R,
) -> Result<(Vec<RecordFrame>, Vec<FrameTelemetry>), ParquetRecordingError> {
    let builder = ParquetRecordBatchReaderBuilder::try_new(input)?;
    let reader = builder.build()?;
    let mut frames = Vec::new();
    let mut telemetry = Vec::new();
    for batch_res in reader {
        let batch = batch_res?;
        let schema = batch.schema();
        let col = |name: &str, fallback: usize| -> Result<&ArrayRef, ParquetRecordingError> {
            let i = schema.index_of(name).unwrap_or(fallback);
            if i >= batch.num_columns() { return Err(ParquetRecordingError::Corrupted(format!("column {name} is missing"))); }
            Ok(batch.column(i))
        };
        let ts_col = col("timestamp", 0)?.as_any().downcast_ref::<Float64Array>()
            .ok_or_else(|| ParquetRecordingError::Corrupted("timestamp column is not float64".into()))?;
        let list = |name: &str, fallback: usize| -> Result<&ListArray, ParquetRecordingError> {
            let a = col(name, fallback)?.as_any().downcast_ref::<ListArray>()
                .ok_or_else(|| ParquetRecordingError::Corrupted(format!("{name} is not a list")))?;
            if a.value_type() != DataType::Float32 {
                return Err(ParquetRecordingError::Corrupted(format!("{name} items are {}, not float32", a.value_type())));
            }
            Ok(a)
        };
        let obs_col = list("observation.state", 1)?;
        let act_col = list("action", 2)?;

        let rel_seq_col = match schema.index_of("release_seq") {
            Ok(i) => Some(
                batch.column(i).as_any().downcast_ref::<UInt64Array>()
                    .ok_or_else(|| ParquetRecordingError::Corrupted("release_seq column is not uint64".into()))?,
            ),
            Err(_) => None,
        };
        let fb_rx_col = match schema.index_of("fb_rx_t") {
            Ok(i) => {
                let a = batch.column(i).as_any().downcast_ref::<ListArray>()
                    .ok_or_else(|| ParquetRecordingError::Corrupted("fb_rx_t column is not a list".into()))?;
                if a.value_type() != DataType::Float64 {
                    return Err(ParquetRecordingError::Corrupted(format!(
                        "fb_rx_t items are {}, not float64",
                        a.value_type()
                    )));
                }
                Some(a)
            }
            Err(_) => None,
        };
        let fb_seq_col = match schema.index_of("fb_seq") {
            Ok(i) => {
                let a = batch.column(i).as_any().downcast_ref::<ListArray>()
                    .ok_or_else(|| ParquetRecordingError::Corrupted("fb_seq column is not a list".into()))?;
                if a.value_type() != DataType::UInt64 {
                    return Err(ParquetRecordingError::Corrupted(format!(
                        "fb_seq items are {}, not uint64",
                        a.value_type()
                    )));
                }
                Some(a)
            }
            Err(_) => None,
        };
        let out_mask_col = match schema.index_of("out_submitted_mask") {
            Ok(i) => Some(
                batch.column(i).as_any().downcast_ref::<UInt32Array>()
                    .ok_or_else(|| ParquetRecordingError::Corrupted("out_submitted_mask column is not uint32".into()))?,
            ),
            Err(_) => None,
        };
        let out_disp_col = match schema.index_of("out_disposition") {
            Ok(i) => Some(
                batch.column(i).as_any().downcast_ref::<UInt8Array>()
                    .ok_or_else(|| ParquetRecordingError::Corrupted("out_disposition column is not uint8".into()))?,
            ),
            Err(_) => None,
        };

        for i in 0..batch.num_rows() {
            if ts_col.is_null(i) || obs_col.is_null(i) || act_col.is_null(i) {
                return Err(ParquetRecordingError::Corrupted(format!("row {i} has a null value")));
            }
            frames.push(RecordFrame {
                timestamp: ts_col.value(i),
                observation_state: obs_col.value(i).as_primitive::<arrow::datatypes::Float32Type>().values().to_vec(),
                action: act_col.value(i).as_primitive::<arrow::datatypes::Float32Type>().values().to_vec(),
            });
            let fb_rx_t = fb_rx_col.and_then(|c| {
                (!c.is_null(i)).then(|| {
                    let v = c.value(i);
                    let arr = v.as_primitive::<arrow::datatypes::Float64Type>();
                    (0..arr.len())
                        .map(|k| (!arr.is_null(k)).then(|| arr.value(k)))
                        .collect()
                })
            });
            let fb_seq = fb_seq_col.and_then(|c| {
                (!c.is_null(i)).then(|| {
                    let v = c.value(i);
                    let arr = v.as_primitive::<arrow::datatypes::UInt64Type>();
                    (0..arr.len())
                        .map(|k| (!arr.is_null(k)).then(|| arr.value(k)))
                        .collect()
                })
            });
            telemetry.push(FrameTelemetry {
                release_seq: rel_seq_col.and_then(|c| (!c.is_null(i)).then(|| c.value(i))),
                fb_rx_t,
                fb_seq,
                out_submitted_mask: out_mask_col.and_then(|c| (!c.is_null(i)).then(|| c.value(i))),
                out_disposition: out_disp_col.and_then(|c| (!c.is_null(i)).then(|| c.value(i))),
            });
        }
    }
    Ok((frames, telemetry))
}
