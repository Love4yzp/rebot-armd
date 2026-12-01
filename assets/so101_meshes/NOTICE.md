# SO-ARM101 visual meshes

Source: https://github.com/TheRobotStudio/SO-ARM100 (SO-101 STL meshes, as in `assets/so101/` of the armd
repository). Copyright (c) 2024 TheRobotStudio and Hugging Face contributors. Licensed under the Apache
License, Version 2.0 (`/usr/share/doc/rebot-teleop/LICENSE-APACHE` in the rebot-teleop package,
http://www.apache.org/licenses/LICENSE-2.0).

Modifications: the meshes were welded on a 0.8 mm grid and packed into `arm.bin` (vertex positions
quantized to 16 bits per axis within each part's bounding box, triangle indices) by
`scripts/decimate_meshes.py --so101`; `manifest.json` maps each mesh file name to its part.
