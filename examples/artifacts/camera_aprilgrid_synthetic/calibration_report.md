# Camera Calibration Report

## Summary

- sensor_id: camera:cam0
- solver_name: opencv_pinhole
- camera_model: pinhole
- target_type: aprilgrid
- image size: 640 x 480
- quality status: passed
- profile: default

- generated artifacts:
- result.yaml
- quality.yaml
- reprojection_report.yaml
- reprojection_residuals.yaml
- calibration_report.md

## Intrinsics

| parameter | value |
| --- | --- |
| fx | 499.9997 |
| fy | 504.9997 |
| cx | 319.9999 |
| cy | 240.0000 |

- distortion coefficients (radtan):
- k0: -0.000000
- k1: -0.000000
- k2: 0.000000
- k3: -0.000000
- k4: -0.000003

## Dataset / Observation Counts

- view_count: 9
- observation_count: 576
- total_point_count: 576
- image_width: 640
- image_height: 480

## Quality

- status: passed
- decision: All quality gates passed.
- view_count: 9
- correspondence_count: 576
- rms_reprojection_error_px: 0.000010
- max_reprojection_error_px: 0.000031
- severe_residual_fraction: 0.000000

- warnings:
- (none)

- rejection_reasons:
- (none)

## Quality Gate Decisions

| gate | measured | threshold | decision | reason |
| --- | --- | --- | --- | --- |
| result_success | n/a | n/a | pass | calibration result success is true |
| intrinsics_finite | n/a | n/a | pass | camera intrinsics are finite |
| focal_length_positive | 499.999679 | n/a | pass | focal lengths are positive |
| distortion_finite | n/a | n/a | pass | distortion coefficients are finite |
| rms_reprojection_error | 0.000010 | <= 2.000000 | pass | solver RMS reprojection error within profile limit |
| principal_point_in_image | 319.999932 | n/a | pass | principal point lies inside the image bounds |
| minimum_view_count | 9.000000 | <= 5.000000 | pass | view count meets profile minimum |
| minimum_observation_count | 576.000000 | <= 100.000000 | pass | observation count meets profile minimum |
| reprojection_rmse | 0.000006 | <= 2.000000 | pass | global reprojection RMSE within profile limit |
| reprojection_max_error | 0.000031 | warn 5.000000 / fail 15.000000 | pass | global reprojection max error within profile limit |
| reprojection_worst_view_rmse | 0.000008 | <= 2.000000 | pass | worst-view RMSE within profile limit |
| reprojection_outlier_view_count | 0.000000 | <= 0.050000 | pass | outlier view fraction within profile limit |
| residual_max_error | 0.000031 | warn 5.000000 / fail 15.000000 | pass | global residual max error within profile limit |
| residual_corner_outlier_fraction | 0.000000 | <= 0.010000 | pass | corner outlier fraction within profile limit |
| residual_severe_corner_fraction | 0.000000 | <= 0.010000 | pass | severe corner fraction within profile limit |
| residual_metrics_match_reprojection | n/a | n/a | pass | residual metrics match reprojection report |

| check | ok |
| --- | --- |
| result_success_ok | true |
| intrinsics_finite_ok | true |
| principal_point_in_image_ok | true |
| focal_length_positive_ok | true |
| distortion_finite_ok | true |
| rms_reprojection_error_ok | true |
| minimum_view_count_ok | true |
| minimum_observation_count_ok | true |
| reprojection_report_available_ok | true |
| reprojection_rmse_ok | true |
| reprojection_max_error_ok | true |
| reprojection_worst_view_rmse_ok | true |
| reprojection_outlier_view_count_ok | true |
| residual_report_available_ok | true |
| residual_max_error_ok | true |
| residual_corner_outlier_count_ok | true |
| residual_severe_corner_count_ok | true |
| residual_metrics_match_reprojection_ok | true |

## Reprojection Metrics

- rmse_px: 0.000006
- mean_error_px: 0.000001
- median_error_px: 0.000000
- max_error_px: 0.000031
- worst_view_rmse_px: 0.000008
- worst_view_max_error_px: 0.000031
- views_over_max_error_threshold: 0
- views_over_rmse_threshold: 0

## Residual Metrics

- residual_rmse_px: 0.000006
- residual_mean_error_px: 0.000001
- residual_median_error_px: 0.000000
- residual_max_error_px: 0.000031
- residual_corner_count: 576
- corners_over_warning_threshold: 0
- corners_over_severe_threshold: 0

- worst corner:
- view_index: 0
- frame_path: /fixtures/synthetic/april_0000.bmp
- id: 12
- residual_norm_px: 0.000031

## Top Views

| view_index | frame_path | rmse_px | max_error_px | point_count |
| --- | --- | --- | --- | --- |
| 0 | /fixtures/synthetic/april_0000.bmp | 0.000006 | 0.000031 | 64 |
| 1 | /fixtures/synthetic/april_0001.bmp | 0.000006 | 0.000031 | 64 |
| 2 | /fixtures/synthetic/april_0002.bmp | 0.000006 | 0.000031 | 64 |
| 3 | /fixtures/synthetic/april_0003.bmp | 0.000006 | 0.000031 | 64 |
| 4 | /fixtures/synthetic/april_0004.bmp | 0.000008 | 0.000031 | 64 |

## Notes

- Residual convention: projected - observed
- This report is derived from machine-readable YAML artifacts.
- No image data or per-corner dumps are included.

