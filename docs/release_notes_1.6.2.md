# armd 1.6.2 release notes

## Workspace checks

RT tracking and servo use the legacy workspace sweep with 16 shared bisections per release.
Braking can use 7 additional bisections through 119 workspace slots and 6 above that size.
This can admit a valid brake step after tracking has exhausted the shared allowance.

Prepared joint commands over WebSocket retry an unproved live measured-to-commanded bridge
from fresh feedback, with up to three attempts under the original request deadline.
A bridge that still cannot be certified returns `PLAN_STALE`. In 1.6.1, the install check
could admit a joint move with up to 20 mrad of measured drift without proving that bridge.
