//! Torque-off while stopped (E-stop / Fault): Rule A′ integration tests on both owners
//! (legacy SupervisorInner / ArmSupervisor / WS / REST and RT executor ReleaseFixture).

include!("part_1.rs");
include!("part_2.rs");
include!("part_3.rs");
include!("part_4.rs");
include!("part_5.rs");
include!("part_6.rs");
include!("part_7.rs");
include!("part_8.rs");
include!("part_9.rs");
include!("part_10.rs");
include!("idle_disarm.rs");

mod exempt_tx_baseline;
