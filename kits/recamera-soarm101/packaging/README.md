# Packaging

This kit has no packaging of its own. The `rebot-teleop` deb built from the
[B601-DM kit](../../recamera-b601dm/packaging/) stages `so_arm101.json`, the URDF
(`so101_new_calib.urdf`), the mesh manifest, the mesh binary and notices, and bundles
`rebot-vision`. The same init script and gallery manifest serve both kits.

Settings that select this kit, in `/userdata/local/apps/rebot-teleop.config.json`:

```json
{ "arm": { "follower_model": "so-arm101", "serial_port": "/dev/ttySC0" } }
```

Profile lookup order in `K92rebot-teleop`: `/userdata/rebot-teleop/profile/so_arm101.json`,
then `/usr/share/rebot-teleop/profile/so_arm101.json`.

armd 1.6.3 starts SO-ARM101 on the real-time executor with Feetech startup checks enabled.
The selected profile must contain the `feetech` block. Keep qualification runs supervised.
