# pm01_navigation_perception

[简体中文](README.md) | English

Converts Livox messages and deskewed LIO clouds into horizontal scans. During mapping, SLAM matches each available valid scan and selects keyframes to add to the map.

The driver converts `/livox/lidar` to `/livox/points`. Localization selects returns near lidar height from `/cloud_registered_body` → `/pm01/deskewed_points` to produce `/scan` and, during mapping, `/mapping_scan`. Configure the height band in `config/matching/scan.yaml`.

planar_scan is the sole publisher of odom→navigation_base. Measurement timestamps are preserved; a missing transform at that timestamp is not replaced with the latest TF.
