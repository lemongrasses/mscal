# Camera Calibration Report

## Summary

- sensor_id: camera:cam0
- solver_name: opencv_pinhole
- camera_model: pinhole
- image size: 1280 x 720
- quality status: passed
- profile: default

## Intrinsics

| parameter | value |
| --- | --- |
| fx | 578.1500 |
| fy | 580.0100 |
| cx | 635.3500 |
| cy | 374.1900 |

## Distortion (radtan)

| coefficient | value |
| --- | --- |
| k1 | -0.077000 |
| k2 | 0.070000 |
| p1 | -0.000630 |
| p2 | -0.000800 |
| k3 | -0.035000 |

## Reprojection

| metric | value |
| --- | --- |
| rms reprojection error (px) | 0.5350 |
| mean error (px) | 0.4470 |
| median error (px) | 0.3890 |
| max error (px) | 3.6480 |
| views used | 6 |
| total observations | 432 |

## Quality Gates

| gate | result |
| --- | --- |
| result_success_ok | pass |
| intrinsics_finite_ok | pass |
| principal_point_in_image_ok | pass |
| focal_length_positive_ok | pass |
| distortion_finite_ok | pass |
| rms_reprojection_error_ok | pass |
| minimum_view_count_ok | pass |
| minimum_observation_count_ok | pass |
| reprojection_report_available_ok | pass |
| reprojection_rmse_ok | pass |
| reprojection_max_error_ok | pass |
| reprojection_worst_view_rmse_ok | pass |
| reprojection_outlier_view_count_ok | pass |
