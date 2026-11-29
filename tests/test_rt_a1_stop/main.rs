//! Stage 3 §2 PR A1 acceptance tests:
//! - REST & WS E-stop (`trigger_e_stop_checked`, no synthetic epoch-0) and WS urgent Stop with all ordinary queues saturated
//! - Emergency E-stop intake behind 64+ backlogged ordinary WS frames & saturated outbound channel
//! - Stale/foreign callers, owner-serialized lease auth, REST lease restrictions, legacy stop semantics & startup gate
//! - Simultaneous REST/WS E-stops with intervening `clear_fault`, delayed Stop + E-stop non-regressing reply order
//! - No stale dynamic CAN frames across all 7 joints from exact owner-apply boundary (`DamiaoArmDriver<FakeBus>`)
//! - Live `alloc_timing=true` zero-alloc/zero-free RT stop/E-stop/apply_stop proof + positive control, refusal wake, park, panic-before-publish (Stop & E-stop)
include!("part_1.rs");
include!("part_2.rs");
include!("part_3.rs");
include!("part_4.rs");
