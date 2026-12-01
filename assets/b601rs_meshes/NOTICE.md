# reBot B601-RS visual meshes

Source: https://github.com/Seeed-Projects/reBot-DevArm, directory `Rebot_Arm_description/RS/meshes/visual` and
`Rebot_Arm_description/RS/meshes/shared`, commit b2287b6 (the visual meshes named by
`Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf`; the `wrist_*` camera meshes are not included).
Copyright 2026 Seeed Studio Co., Ltd. Licensed under CERN-OHL-W-2.0 (`LICENSE-CERN-OHL-W-2.0.txt`).

Modifications (2026-12-01): each part was simplified with meshoptimizer to a surface deviation of at most
0.5 mm (from 732,310 to 81,154 triangles in total) by `scripts/decimate_meshes.py --rs` of the armd
repository, and all parts were packed into `arm.bin` (vertex positions quantized to 16 bits per axis within
each part's bounding box, triangle indices). `manifest.json` maps each mesh file name of `ReBot_Arm_RS.urdf`
to its part, with the URDF material colour and the part's offset in `arm.bin`; the byte layout is in the
docstring of that script. The unmodified source is the directory named above.
