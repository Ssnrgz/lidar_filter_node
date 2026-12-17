# lidar_filter_node

[![CI](https://github.com/Ssnrgz/lidar_filter_node/actions/workflows/ci.yml/badge.svg)](https://github.com/Ssnrgz/lidar_filter_node/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

ROS 2 Humble tabanlı, PCL (Point Cloud Library) kullanarak ham LiDAR verilerini (`sensor_msgs/msg/PointCloud2`) işleyen modüler, doğrulanabilir ve dinamik parametreli bir filtreleme düğümü.

## İşlem Hattı (Pipeline) Sırası
Her aşama `config/params.yaml` veya runtime `ros2 param set` üzerinden açılıp kapatılabilir:

1. **NaN / Inf Temizliği:** Geçersiz sensör noktaları temizlenir.
2. **Robot Gövdesi Filtresi (`CropBox`):** Aracın/robotun kendi şasisine çarpan yansımalar kesilir.
3. **Radyal Menzil Filtresi:** `min_range` altı ve `max_range` üstü noktalar kare-mesafe karşılaştırmasıyla hızlıca elenir.
4. **Eğim Telafisi (`lidar_roll_deg`, `lidar_pitch_deg`):** Eğik monte edilmiş LiDAR verisi yatay düzleme hizalanır (isteğe bağlı olarak çıkışta tekrar sensör eksenine geri döndürülür).
5. **Yükseklik / Zemin-Tavan Filtresi (`PassThrough Z`):** `lidar_height`, `ground_clearance` ve `max_height` değerlerine göre zemin ve tavan noktaları Voxel/SOR öncesinde elenir (`z_min = -lidar_height + ground_clearance`, `z_max = max_height - lidar_height`).
6. **Voxel Grid Filtresi:** Nokta bulutu yoğunluğu optimize edilir.
7. **Statistical Outlier Removal (SOR):** Havada asılı kalan sahte gürültüler temizlenir.

## Özellikler
* **Dinamik Parametre Doğrulama:** `on_set_parameters_callback` ile geçersiz değerler (ör. negatif `voxel_leaf_size`, `max_height <= ground_clearance`) çalışma anında reddedilir.
* **Yapılandırılabilir Topic & QoS:** `input_topic`, `output_topic` ve `use_sensor_data_qos` (`SensorDataQoS` / Best-Effort) parametreleri YAML üzerinden ayarlanır.
* **Performans Loglaması:** Her 2 saniyede bir ham/filtrelenmiş nokta sayısı ve işlem süresi (ms) raporlanır.
* **Hatalı yapılandırmayla açılmaz:** Başlangıç parametreleri tutarsızsa düğüm nedenini yazarak çıkış kodu 1 ile kapanır (yanlış ayarla filtrelemek yerine).

## Tasarım ve Testler
Filtre zinciri ROS'tan bağımsız bir kütüphanede (`include/lidar_filter_node/filter_pipeline.hpp`); düğüm yalnızca mesaj dönüşümü ve parametre yönetimi yapar. Böylece her aşama ROS grafiği çalıştırmadan gtest ile sentetik bulutlar üzerinde test edilir (`test/test_filter_pipeline.cpp`):

* Parametre doğrulaması (NaN, sınır ve tutarlılık hataları)
* `is_dense = true` bildirilen bulutlarda bile NaN/Inf temizliği (PCL'in `removeNaNFromPointCloud` fonksiyonu bu durumda kontrolü atlar)
* Menzil, robot gövdesi, yükseklik, Voxel Grid ve SOR aşamaları
* Eğim telafisi: öne eğik monte edilmiş sensörde eğik zeminin tamamen kesildiği, engelin korunduğu ve `restore_sensor_frame` ile sensör eksenine doğru dönüldüğü

```bash
colcon build --packages-select lidar_filter_node
colcon test --packages-select lidar_filter_node && colcon test-result --verbose
```

Her PR'da GitHub Actions, `ros:humble` konteynerinde `-Werror` ile derleyip testleri çalıştırır.

## Parametre Açıklamaları (`config/params.yaml`)

| Grup | Parametre | Varsayılan | Açıklama |
| :--- | :--- | :--- | :--- |
| **Topic / QoS** | `input_topic` | `"/velodyne_points"` | Giriş `PointCloud2` topic adı (başlangıçta okunur) |
| | `output_topic` | `"/velodyne_points_filtered"` | Çıkış `PointCloud2` topic adı (başlangıçta okunur) |
| | `use_sensor_data_qos` | `true` | `true` ise `SensorDataQoS` (Best-Effort), `false` ise `QoS(10)` |
| **Eğim Telafisi** | `enable_tilt_compensation` | `false` | Roll/Pitch hizalamasını açar/kapatır |
| | `restore_sensor_frame` | `true` | Filtre sonrası noktaları sensör eksenine geri döndürür (TF uyumu) |
| | `lidar_roll_deg` / `lidar_pitch_deg` | `0.0` / `0.0` | Sensör montaj açısı (derece, ROS REP-103) |
| **Yükseklik / Zemin** | `enable_height_filter` | `true` | Z ekseni yükseklik filtresini açar/kapatır |
| | `lidar_height` | `0.80` | LiDAR'ın yerden montaj yüksekliği (m) |
| | `ground_clearance` | `0.15` | Zeminden kesilecek alt güvenlik payı (m) |
| | `max_height` | `2.20` | Yerden itibaren tutulacak üst yükseklik sınırı (m) |
| **Menzil** | `enable_range_filter` | `true` | Radyal mesafe filtresini açar/kapatır |
| | `min_range` / `max_range` | `0.40` / `30.0` | Minimum ve maksimum geçerli mesafe (m) |
| **Robot Gövdesi** | `enable_ego_box_filter` | `false` | Robot gövdesini kesen `CropBox` filtresini açar/kapatır |
| | `ego_min_x/y/z`, `ego_max_x/y/z` | `[-0.5, 0.5]` vb. | Sensör ekseninde silinecek gövde kutusu sınırları (m) |
| **Voxel Grid** | `enable_voxel_filter` | `true` | Voxel seyreltmeyi açar/kapatır |
| | `voxel_leaf_size` | `0.05` | 3B küp kenar uzunluğu (m) |
| **SOR Gürültü** | `enable_sor_filter` | `true` | İstatistiksel gürültü filtresini açar/kapatır |
| | `sor_mean_k` | `50` | Analiz edilecek komşu nokta sayısı |
| | `sor_stddev_mul_thresh` | `1.0` | Standart sapma çarpan eşiği |

## Çalıştırma ve Dinamik Kalibrasyon

```bash
colcon build --packages-select lidar_filter_node
source install/setup.bash
ros2 launch lidar_filter_node filter_launch.py
```

Çalışma anında parametreleri anlık olarak değiştirebilirsiniz:
```bash
ros2 param set /lidar_filter_node lidar_height 0.95
ros2 param set /lidar_filter_node ground_clearance 0.20
ros2 param set /lidar_filter_node voxel_leaf_size 0.10
ros2 param set /lidar_filter_node enable_sor_filter false
```

---

# lidar_filter_node (English)

A modular, validated, and dynamically reconfigurable ROS 2 Humble node that filters raw LiDAR point clouds (`sensor_msgs/msg/PointCloud2`) using PCL (Point Cloud Library).

## Processing Pipeline
Each stage can be toggled on/off via `config/params.yaml` or at runtime with `ros2 param set`:

1. **NaN / Inf Removal:** Strips invalid sensor measurements.
2. **Ego-Vehicle Box Filter (`CropBox`):** Removes self-reflections from the robot/vehicle chassis.
3. **Radial Range Filter:** Fast squared-distance filtering between `min_range` and `max_range`.
4. **Tilt Compensation (`lidar_roll_deg`, `lidar_pitch_deg`):** Levels tilted LiDAR scans before height filtering (optionally rotating filtered points back to the original sensor frame via `restore_sensor_frame` for TF alignment).
5. **Height / Ground & Ceiling Filter (`PassThrough Z`):** Removes ground and overhead points using `lidar_height`, `ground_clearance`, and `max_height` (`z_min = -lidar_height + ground_clearance`, `z_max = max_height - lidar_height`) before Voxel/SOR to reduce CPU load.
6. **Voxel Grid Downsampling:** Reduces point cloud density uniformly.
7. **Statistical Outlier Removal (SOR):** Eliminates sparse floating noise.

## Features
* **Runtime Parameter Validation:** `on_set_parameters_callback` rejects invalid values (e.g., non-positive `voxel_leaf_size`, `max_height <= ground_clearance`) cleanly at runtime.
* **Configurable Topics & QoS:** `input_topic`, `output_topic`, and `use_sensor_data_qos` (`SensorDataQoS` / Best-Effort) are configured via YAML.
* **Performance Diagnostics:** Throttled logging every 2 seconds reports raw/filtered point counts and processing latency (ms).
* **Fails fast:** inconsistent startup parameters stop the node with a clear message and exit code 1 instead of filtering with a bad configuration.

## Design & Tests
The pipeline is a ROS-independent library (`include/lidar_filter_node/filter_pipeline.hpp`); the node only converts messages and manages parameters. Every stage is unit-tested with gtest on synthetic clouds, without a ROS graph: parameter validation, NaN/Inf removal even when a cloud claims `is_dense = true` (where PCL's `removeNaNFromPointCloud` skips the check), range, ego box, height, voxel grid, SOR, and tilt compensation (a tilted floor is fully removed, an obstacle is kept, and `restore_sensor_frame` maps it back to the sensor frame). CI builds with `-Werror` and runs the tests in a `ros:humble` container on every PR.

## Parameter Descriptions (`config/params.yaml`)

| Group | Parameter | Default | Description |
| :--- | :--- | :--- | :--- |
| **Topic / QoS** | `input_topic` | `"/velodyne_points"` | Input `PointCloud2` topic name (startup only) |
| | `output_topic` | `"/velodyne_points_filtered"` | Output `PointCloud2` topic name (startup only) |
| | `use_sensor_data_qos` | `true` | Uses `SensorDataQoS` (Best-Effort) if `true`, otherwise `QoS(10)` |
| **Tilt Compensation** | `enable_tilt_compensation` | `false` | Enables/disables roll/pitch leveling |
| | `restore_sensor_frame` | `true` | Rotates filtered points back to the sensor frame (TF compatibility) |
| | `lidar_roll_deg` / `lidar_pitch_deg` | `0.0` / `0.0` | Sensor mounting angles in degrees (ROS REP-103) |
| **Height / Ground** | `enable_height_filter` | `true` | Enables/disables Z-axis height filtering |
| | `lidar_height` | `0.80` | LiDAR mounting height above ground (m) |
| | `ground_clearance` | `0.15` | Height above ground to cut out as floor/ground (m) |
| | `max_height` | `2.20` | Maximum height above ground to retain (m) |
| **Range** | `enable_range_filter` | `true` | Enables/disables radial distance filtering |
| | `min_range` / `max_range` | `0.40` / `30.0` | Minimum and maximum valid radial distance (m) |
| **Ego-Vehicle Box** | `enable_ego_box_filter` | `false` | Enables/disables `CropBox` self-filter |
| | `ego_min_x/y/z`, `ego_max_x/y/z` | `[-0.5, 0.5]` etc. | Bounding box dimensions around the robot in sensor frame (m) |
| **Voxel Grid** | `enable_voxel_filter` | `true` | Enables/disables voxel downsampling |
| | `voxel_leaf_size` | `0.05` | 3D voxel cube side length (m) |
| **SOR Noise** | `enable_sor_filter` | `true` | Enables/disables statistical outlier removal |
| | `sor_mean_k` | `50` | Number of nearest neighbors to analyze |
| | `sor_stddev_mul_thresh` | `1.0` | Standard deviation multiplier threshold |

## Build & Dynamic Calibration

```bash
colcon build --packages-select lidar_filter_node
source install/setup.bash
ros2 launch lidar_filter_node filter_launch.py
```

Modify parameters dynamically at runtime:
```bash
ros2 param set /lidar_filter_node lidar_height 0.95
ros2 param set /lidar_filter_node ground_clearance 0.20
ros2 param set /lidar_filter_node voxel_leaf_size 0.10
ros2 param set /lidar_filter_node enable_sor_filter false
```
