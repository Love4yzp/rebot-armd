//! Action `measure_multiview` against the in-process armd (built-in B601-DM config, no driver)
//! with a fake vision provider that renders the scene (tests/render) from the camera pose of the
//! measured joints: JPEG snapshots letterboxed like rebot-vision's 640x640 `/snapshot.jpg`, and a
//! YOLO box of the object. Like rebot-vision with inference idle, `/snapshot.jpg` returns the
//! frame of the last trigger (a new render at the joints of that moment), not a fresh one.
//! Covers: success, target lost, a refused view pose (fallback offset), the end on lease loss, a
//! stale snapshot from another pose, a snapshot that never refreshes, and the camera rotation
//! refinement (`pose_refine`): a rotation error per view, ArUco marker corners from the provider.
include!("part_1.rs");
include!("part_2.rs");
