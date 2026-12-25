# Public recordings we do not have that could judge steps 1 and 2

Written 2026-12-25, 20:55 from the datasets' own pages. **Nothing downloaded; the owner decides.** "?" = the page does not say.

| | Recording | Size | Licence | What it could judge |
|---|---|---|---|---|
| 1 | **[UMA-VI](https://mapir.isa.uma.es/mapirwebsite/?p=2108)**, uEye stereo, 752×480, same lens model as EuRoC and the rig (radtan), AprilGrid. [Files](https://zenodo.org/records/7809282): `calib_cam-ueyeMEDIUM`, `calib_imu-ueyeENG2` | 3.3 + 1.8 GB | CC BY 4.0 | **Best fit.** Step 1 and step 2 with published values (Kalibr), two lenses nobody here has seen. The dataset's page names three step 1 recordings of the uEye; the file list shows one |
| 2 | [TUM rolling shutter](https://cvg.cit.tum.de/data/datasets/rolling-shutter-dataset), `calib-cam1`, `calib-imu1`, both recorded with global shutter | ? | ? | Step 1 and 2 with a published result; fisheye, much like TUM-VI |
| 3 | [Oxford Spires](https://dynamic.robots.ox.ac.uk/datasets/oxford-spires/), three cameras, 1440×1080, fisheye; calibration on three days | ? | CC BY-NC-SA 4.0 | How far step 1 moves between days; also has a LiDAR |
| 4 | [Rosario v2](https://cifasis.github.io/rosariov2/), RealSense D435i, 1280×720, with a calibration recording | ? | CC BY 4.0 | Step 1 and 2 with a cheap camera, narrower lens |
| 5 | [VCU-RVI](https://vcu-rvi-dataset.github.io/2020/08/14/Dataset-Download), camera + IMU calibration recording | ? | ? | Step 2 only; its authors say Kalibr did worse than the maker's own values |

- **Suggestion: number 1 alone, about 5 GB.** It would be the only real unopened judge for step 1 with the rig's kind of lens model.
- No page names a truth for the camera's place that does not itself come from a calibration.
- One more, TRNeRF (University of Michigan), refused the request and was not read.
