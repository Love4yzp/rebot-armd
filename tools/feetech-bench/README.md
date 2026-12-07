# Feetech bench

Standalone Linux measurement CLI for the six STS3215 servos of an SO-ARM101 on
the reCamera's `/dev/ttySC0` at 1 Mbaud. Run with the arm supported, local
power cutoff available, and `armd` stopped. The tool reserves the UART with
flock and TIOCEXCL and checks IDs 1 through 6 for torque off before any probe.
Ctrl+C, SIGTERM and errors after UART setup trigger a best-effort broadcast
torque-off. A write or queue drain alone cannot verify the resulting servo state.

Build from this directory with `cargo build --release --target riscv64gc-unknown-linux-musl`.
Run the parser tests on a Linux host with `cargo test`.

```sh
feetech-bench b2-lengths --ids 1..6 --addr 0x28 --lens 1,3,4,5,6,7,9,10 --reps 200
feetech-bench b1-latency --minutes 30
feetech-bench b3-broadcast-off
feetech-bench b4-goal-at-torque0 --id 1
feetech-bench fifo --bursts
feetech-bench eeprom-ack --id 1 --i-know
```

Each run emits JSONL exchange records and a final summary. Times ending in
`_ns` use a monotonic clock relative to process start or the explicitly named
event. RX timestamps record userspace read completion. Bytes delivered together
share a timestamp. OUTQ zero refers to the kernel queue. Measure UART wire
edges separately to establish hidden bridge/FIFO delay. The UART protocol has
no request sequence number. The capture window and frame checks describe
observed data and cannot disambiguate an arbitrarily late, identical reply.

- B2 checks frame counts, IDs, checksums and exact payload lengths. It reads
  registers `0x28..=0x37` one byte at a time before and after the sweep.
- B1 captures through 100 ms after each write return. Histogram buckets use
  inclusive upper bounds, with a final overflow bucket and a separate missing
  count. Invalid replies still contribute any observed timing.
- B3 excludes an exact TX echo from the 20 ms silence assertion. Raw bytes
  remain in the exchange record.
- B4 schedules reads at 5, 20 and 100 ms after the goal write returns and
  records actual dispatch delays.
- FIFO matches the 26-byte six-axis Hold packet length using concatenated
  torque-off frames. It also samples 8-byte writes, both with and without a
  preceding burst. Use `initial_outq` to identify whether the kernel queue was
  still busy. The echo fields identify exact leading TX bytes.
- EEPROM requires `--i-know` and an initially locked servo. It writes the
  original return-delay value and checks its value and lock afterward. A missing
  ACK is reported separately from successful readback.
