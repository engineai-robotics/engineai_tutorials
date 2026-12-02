# pm01_navigation_perception

简体中文 | [English](README.en.md)

转换 Livox 消息和 LIO 去畸变点云，生成水平扫描。建图时每帧有效扫描都交给 SLAM 匹配，由 SLAM 选择写入地图的关键帧。

`/livox/lidar` 转为 `/livox/points`。定位使用 `/cloud_registered_body` → `/pm01/deskewed_points` 中雷达高度附近的回波，生成 `/scan` 和建图时的 `/mapping_scan`。扫描高度范围由 `config/matching/scan.yaml` 设置。

planar_scan 唯一发布 odom→navigation_base；保留测量时间，缺同刻 TF 时不使用最新 TF。
