# armd 1.6.2 release notes

## Workspace checks

Both control owners use a shared workspace sweep budget of 16 bisections per release.
The budget allows up to 64 if a point or capsule keep-out box constraint remains unresolved in
the interval currently being swept in chronological order. Reach and self-collision use the
existing sweep with the 16-bisection budget.
Legacy control used a fixed 64-bisection budget in 1.6.1, including releases away from keep-out boxes.
For linear joint steps, a curvature bound proves floor and outer-face clearance for points and capsules,
and can prove directional retreat for points. Intruding capsules retain the chronological sweep.
RT braking can use 7 additional bisections through 119 workspace slots and 6 above that size.
This reserve can admit a valid brake step after tracking has exhausted the shared allowance.

In the keep-out retreat regression, both sweep paths exhausted 16 bisections and passed
with a budget of 64 after 37 bisections. Planned-motion tracking still latches a fault on exhaustion.
Sweeping near a keep-out box in a large workspace can overrun the 20 ms control period.
The S7b SG2002 benchmark with 64 shared bisections recorded 25.2 ms p99 at 183 slots.
A control period can occasionally be skipped, and the motors hold their last command
(Damiao `TIMEOUT` 100 ms).

1.6.3 plans a derivative-based monotonicity proof for keep-out escapes that preserves the
chronological depth ratchet. Non-latching braking with driver acceptance and staged proof is
also planned for 1.6.3. Recovery for reach and self-collision remains planned across
1.6.3 and 1.6.4.

Prepared joint commands over WebSocket retry an unproved live measured-to-commanded bridge
from fresh feedback, with up to three attempts under the original request deadline.
A bridge that still cannot be certified returns `PLAN_STALE`. In 1.6.1, the install check
could admit a joint move with up to 20 mrad of measured drift without proving that bridge.
