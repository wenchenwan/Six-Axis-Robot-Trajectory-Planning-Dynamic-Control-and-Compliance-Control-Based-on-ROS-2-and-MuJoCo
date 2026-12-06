# Shared-path Cartesian timing comparison

All means and occupancies are weighted by elapsed time. Metrics use 1 ms samples; these are not continuous-time certificates.

TCP derivatives come from the common Cartesian geometry and the exported scalar time law. Fixed-orientation angular velocity, acceleration and jerk are zero by construction.

TOPPRA jerk values describe the regular part inside segments. Acceleration switches, including connections to rest, create impulsive jerk. Finite acceleration differences over 1 ms are reported separately and do not bound those impulses.

| Curve | Solver | Duration [s] | Joint V peak / mean | Joint A peak / mean | Joint regular J peak / mean |
|---|---|---:|---:|---:|---:|
| trefoil | project | 7.582000 | 0.467 / 0.288 | 0.999 / 0.650 | 0.997 / 0.474 |
| trefoil | toppra | 7.352921 | 0.467 / 0.297 | 0.997 / 0.692 | 2.157 / 0.440 |
| conical | project | 8.011000 | 0.404 / 0.289 | 0.996 / 0.865 | 0.998 / 0.545 |
| conical | toppra | 7.804509 | 0.404 / 0.297 | 0.996 / 0.899 | 1.376 / 0.520 |
| lissajous | project | 9.476000 | 0.442 / 0.254 | 0.998 / 0.734 | 0.998 / 0.467 |
| lissajous | toppra | 9.185448 | 0.476 / 0.262 | 0.996 / 0.794 | 2.226 / 0.400 |

The mean above is mean_t(max_joint(abs(value)/limit)), rather than max_joint(mean_t(abs(value)/limit)). Per-axis values, >=95% occupancies and over-limit occupancies are in joint_metrics.csv and metrics.json.

Jerk without an active Cartesian jerk constraint is observation only. A common reference limit, when supplied, is explicitly marked as a reference in metrics.json.

The assembled_pipeline_ms statistic adds separately measured path/IK preparation and solver totals; it is an estimate assembled from independent measurements. actual_pipeline_ms, when present, is measured wall time of a complete pipeline run. Warmup and failed runs are excluded from timing summaries.

| Curve | Solver | Stage | N | Median [ms] | p95 [ms] | Max [ms] |
|---|---|---|---:|---:|---:|---:|
| conical | project | setup_ms | 20 | 0.001 | 0.002 | 0.003 |
| conical | project | core_ms | 20 | 37.748 | 51.789 | 54.254 |
| conical | project | sampling_ms | 20 | 0.582 | 0.800 | 0.885 |
| conical | project | total_ms | 20 | 38.346 | 52.458 | 54.788 |
| conical | project | path_ik_ms | 5 | 1524.178 | 1609.129 | 1615.780 |
| conical | project | assembled_pipeline_ms | 20 | 1567.549 | 1654.776 | 1666.714 |
| conical | toppra | setup_ms | 20 | 0.006 | 0.010 | 0.014 |
| conical | toppra | core_ms | 20 | 4.020 | 4.384 | 4.438 |
| conical | toppra | sampling_ms | 20 | 0.693 | 0.810 | 0.868 |
| conical | toppra | total_ms | 20 | 4.745 | 5.152 | 5.199 |
| conical | toppra | path_ik_ms | 5 | 1524.178 | 1609.129 | 1615.780 |
| conical | toppra | assembled_pipeline_ms | 20 | 1528.812 | 1620.629 | 1620.978 |
| lissajous | project | setup_ms | 20 | 0.001 | 0.002 | 0.002 |
| lissajous | project | core_ms | 20 | 30.789 | 34.170 | 35.985 |
| lissajous | project | sampling_ms | 20 | 0.620 | 0.802 | 1.233 |
| lissajous | project | total_ms | 20 | 31.405 | 34.972 | 37.219 |
| lissajous | project | path_ik_ms | 5 | 1499.698 | 1572.323 | 1575.941 |
| lissajous | project | assembled_pipeline_ms | 20 | 1531.164 | 1607.432 | 1607.517 |
| lissajous | toppra | setup_ms | 20 | 0.010 | 0.018 | 0.023 |
| lissajous | toppra | core_ms | 20 | 4.906 | 6.132 | 8.342 |
| lissajous | toppra | sampling_ms | 20 | 0.924 | 1.150 | 1.277 |
| lissajous | toppra | total_ms | 20 | 5.895 | 7.148 | 9.641 |
| lissajous | toppra | path_ik_ms | 5 | 1499.698 | 1572.323 | 1575.941 |
| lissajous | toppra | assembled_pipeline_ms | 20 | 1505.334 | 1581.784 | 1585.582 |
| trefoil | project | setup_ms | 20 | 0.001 | 0.002 | 0.002 |
| trefoil | project | core_ms | 20 | 29.549 | 36.321 | 36.907 |
| trefoil | project | sampling_ms | 20 | 0.491 | 0.613 | 0.650 |
| trefoil | project | total_ms | 20 | 30.054 | 36.820 | 37.519 |
| trefoil | project | path_ik_ms | 5 | 1472.908 | 1485.830 | 1488.161 |
| trefoil | project | assembled_pipeline_ms | 20 | 1504.051 | 1518.241 | 1518.587 |
| trefoil | toppra | setup_ms | 20 | 0.007 | 0.017 | 0.043 |
| trefoil | toppra | core_ms | 20 | 4.109 | 4.836 | 5.565 |
| trefoil | toppra | sampling_ms | 20 | 0.670 | 0.781 | 0.795 |
| trefoil | toppra | total_ms | 20 | 4.798 | 5.501 | 6.283 |
| trefoil | toppra | path_ik_ms | 5 | 1472.908 | 1485.830 | 1488.161 |
| trefoil | toppra | assembled_pipeline_ms | 20 | 1477.651 | 1493.300 | 1493.621 |
| conical | project | model_load_ms | 3 | 3.954 | 4.309 | 4.349 |
| conical | project | path_preparation_ms | 3 | 1580.615 | 1624.109 | 1628.941 |
| conical | project | input_serialization_ms | 3 | 10.421 | 18.331 | 19.210 |
| conical | project | native_process_and_output_ms | 3 | 72.075 | 78.454 | 79.163 |
| conical | project | actual_pipeline_ms | 3 | 1682.939 | 1712.194 | 1715.444 |
| conical | toppra | model_load_ms | 3 | 3.882 | 4.582 | 4.660 |
| conical | toppra | path_preparation_ms | 3 | 1536.462 | 1806.142 | 1836.106 |
| conical | toppra | input_serialization_ms | 3 | 10.468 | 14.028 | 14.423 |
| conical | toppra | native_process_and_output_ms | 3 | 86.230 | 91.626 | 92.225 |
| conical | toppra | actual_pipeline_ms | 3 | 1635.358 | 1916.209 | 1947.415 |
| lissajous | project | model_load_ms | 3 | 4.332 | 4.504 | 4.523 |
| lissajous | project | path_preparation_ms | 3 | 1512.674 | 1554.107 | 1558.711 |
| lissajous | project | input_serialization_ms | 3 | 9.894 | 9.949 | 9.955 |
| lissajous | project | native_process_and_output_ms | 3 | 78.130 | 79.450 | 79.597 |
| lissajous | project | actual_pipeline_ms | 3 | 1605.827 | 1646.716 | 1651.259 |
| lissajous | toppra | model_load_ms | 3 | 3.268 | 3.591 | 3.627 |
| lissajous | toppra | path_preparation_ms | 3 | 1471.764 | 1504.944 | 1508.630 |
| lissajous | toppra | input_serialization_ms | 3 | 9.750 | 9.787 | 9.791 |
| lissajous | toppra | native_process_and_output_ms | 3 | 98.937 | 101.673 | 101.977 |
| lissajous | toppra | actual_pipeline_ms | 3 | 1584.119 | 1616.707 | 1620.328 |
| trefoil | project | model_load_ms | 3 | 3.554 | 4.558 | 4.670 |
| trefoil | project | path_preparation_ms | 3 | 1567.768 | 1595.521 | 1598.604 |
| trefoil | project | input_serialization_ms | 3 | 13.227 | 14.232 | 14.344 |
| trefoil | project | native_process_and_output_ms | 3 | 75.098 | 99.565 | 102.283 |
| trefoil | project | actual_pipeline_ms | 3 | 1686.123 | 1687.440 | 1687.586 |
| trefoil | toppra | model_load_ms | 3 | 4.064 | 5.810 | 6.004 |
| trefoil | toppra | path_preparation_ms | 3 | 1509.377 | 1849.742 | 1887.561 |
| trefoil | toppra | input_serialization_ms | 3 | 9.968 | 12.751 | 13.060 |
| trefoil | toppra | native_process_and_output_ms | 3 | 82.818 | 82.981 | 82.999 |
| trefoil | toppra | actual_pipeline_ms | 3 | 1606.106 | 1948.327 | 1986.352 |
