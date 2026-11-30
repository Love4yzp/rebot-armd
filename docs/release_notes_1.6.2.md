# armd 1.6.2 release notes

## Workspace checks

Both control owners use 16 shared workspace sweep bisections per release at every workspace size.
For linear joint steps, a curvature bound proves floor and outer-face clearance for points and capsules,
and can prove directional retreat for points. Intruding capsules retain the chronological sweep.
RT braking can use 7 additional bisections through 119 workspace slots and 6 above that size.
This reserve can admit a valid brake step after tracking has exhausted the shared allowance.

Keep-out boxes, reach, and self-collision continue to use the existing sweep. A legal retreat
from a keep-out box can still exhaust the 16 shared bisections and latch a fault during planned-motion
tracking. In the keep-out retreat regression, both sweep paths exhausted 16 bisections and passed
with a budget of 64 after 37 bisections. Non-latching braking with driver acceptance and staged proof
is planned for 1.6.3, and recovery for these remaining constraints is planned across 1.6.3 and 1.6.4.

Prepared joint commands over WebSocket retry an unproved live measured-to-commanded bridge
from fresh feedback, with up to three attempts under the original request deadline.
A bridge that still cannot be certified returns `PLAN_STALE`. In 1.6.1, the install check
could admit a joint move with up to 20 mrad of measured drift without proving that bridge.
