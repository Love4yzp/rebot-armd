# armd 1.6.2 release notes

## Workspace checks

Tracking and servo use the legacy workspace sweep with 64 shared bisections per release.
Braking can use 7 additional bisections through 119 workspace slots and 6 above that size.
This can admit a valid brake step after tracking has exhausted the shared allowance.
