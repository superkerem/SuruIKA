# Çoklu Mobil Robotlarda Merkeziyetsiz Lider Seçimi, Ortak Haritalama ve Otonom Navigasyon

Ankara Üniversitesi Bilgisayar Mühendisliği bitirme projesi. ROS 2 Jazzy, Webots R2025a, Ubuntu 24.04 (WSL2).

## Kurulum ve doğrulama

Depo kökü `~/ros2_ws` dizinidir. `src/webots_ros2`, `build/`, `install/` ve `log/` depoya girmez.

```bash
cd ~/ros2_ws
source scripts/env.sh sim
rosdep install --from-paths src/swarm_interfaces src/swarm_bringup --ignore-src -y
colcon build --symlink-install --packages-select swarm_interfaces swarm_bringup
source scripts/env.sh sim
colcon test --packages-select swarm_interfaces swarm_bringup --return-code-on-test-failure
colcon test-result --all --verbose
```

`scripts/env.sh` ROS 2 ortamını yükler, `ROS_DOMAIN_ID=37` ayarlar ve keşif alanını sınırlar: `sim` yalnızca bu makine, `field` yerel ağ. Farklı bir alan için önce `export SWARM_DOMAIN_ID=<n>` verin.

## Aşamalar

| Aşama | İçerik | Durum |
|---|---|---|
| 1 | Git/CI, `swarm_interfaces`, `swarm_bringup` parametreleri | Tamamlandı |
| 2 | `swarm_sim` ve tek robot testi | Bekliyor |
| 3 | Çekirdek algoritmalar ve 5 düğüm | Bekliyor |
| 4 | `swarm_ground_station`, çoklu robot, `launch_testing` | Bekliyor |
| 5 | `swarm_experiments`, `swarm_analysis`, `swarm_firmware` | Bekliyor |

## Git düzeni

`main` kararlı, `develop` tümleşik daldır. Her iş `feature/<konu>` dalında yapılır, PR ile `develop` dalına girer. Aşama sonunda `develop`, `main` dalına birleştirilir ve etiketlenir.

## Konu arayüzü

Konu adı, mesaj tipi ve QoS tanımlarının tek kaynağı `src/swarm_interfaces/config/topic_contract.yaml` dosyasıdır.

| Konu | Tip | QoS |
|---|---|---|
| `/mission/target` | `swarm_interfaces/MissionTarget` | `RELIABLE`, `TRANSIENT_LOCAL` |
| `/mission/stop` | `std_msgs/Bool` | `RELIABLE`, `TRANSIENT_LOCAL` |
| `/mission/status` | `swarm_interfaces/MissionStatus` | `RELIABLE` |
| `/ground_station/heartbeat` | `std_msgs/Header` | `BEST_EFFORT` |
| `/swarm/heartbeat` | `swarm_interfaces/Heartbeat` | `BEST_EFFORT` |
| `/swarm/leader` | `swarm_interfaces/LeaderAnnouncement` | `RELIABLE`, `TRANSIENT_LOCAL` |
| `/swarm/election` | `swarm_interfaces/ElectionMessage` | `RELIABLE` |
| `/swarm/path` | `nav_msgs/Path` | `RELIABLE`, `TRANSIENT_LOCAL` |
| `/swarm/map_updates` | `swarm_interfaces/MapUpdate` | `RELIABLE` |
| `/swarm/events` | `swarm_interfaces/SwarmEvent` | `RELIABLE` |
| `/robot_N/cmd_vel` | `geometry_msgs/Twist` | `BEST_EFFORT` |
| `/robot_N/odom`, `/robot_N/wheel/odom` | `nav_msgs/Odometry` | `BEST_EFFORT` |
| `/robot_N/scan` | `sensor_msgs/LaserScan` | `BEST_EFFORT` |
| `/robot_N/imu` | `sensor_msgs/Imu` | `BEST_EFFORT` |
| `/robot_N/contact` | `std_msgs/Bool` | `BEST_EFFORT` |
| `/robot_N/battery` | `sensor_msgs/BatteryState` | `BEST_EFFORT` |

Alan anlamları:

- Robot kimlikleri 1'den başlar. `leader_id`, `subject_id` ve `reporter_id` için `0`, "yok" veya "yer istasyonu" demektir.
- `Heartbeat.battery` 0 ile 1 arasında normalize değerdir.
- `Heartbeat.epoch`, robotun kabul ettiği son lider dönemidir.
- `LeaderAnnouncement.priority_score`, aynı dönemde yapılan iki ilanı karşılaştırmak için taşınır.
- `LeaderAnnouncement.formation_order` lideri içermez; ilk eleman birinci takipçidir. Formasyon düzeni değiştiğinde aynı dönem numarasıyla yeniden yayımlanır.
- `GridCell.x` ve `GridCell.y`, `map` çerçevesinde `floor(konum / resolution)` değeridir ve negatif olabilir.
- `GridCell.log_odds` gönderen robotun hücre için güncel mutlak değeridir, artış miktarı değildir.
- `SwarmEvent.duration_ms`, `PATH_PLANNED` ve `REPLANNED` için planlama süresi, `LEADER_LOST` için son yaşam sinyalinden beri geçen süre, `LEADER_ELECTED` için kayıp tespitinden ilana kadar geçen süredir.

## Parametre profilleri

`swarm_params.yaml` ortak değerleri taşır. Yanına tek bir profil dosyası yüklenir. `profile` değeri, `_sim` ve `_field` ekli parametrelerden hangisinin geçerli olduğunu belirler.

| Dosya | `profile` | `use_sim_time` | Kullanım |
|---|---|---|---|
| `profile_sim.yaml` | `sim` | `true` | D1, D2, D3 |
| `profile_twin.yaml` | `field` | `true` | D5: Webots içinde saha hızı ve yanaşma mesafesi |
| `profile_field.yaml` | `field` | `false` | D4 |

## Açık tasarım kararları

| Konu | Sorun | Karar aşaması |
|---|---|---|
| Güvenlik freni ve tampon | Ön ToF `0.15 m` altında robotu durdurur; tampon ise ancak temasla tetiklenir | 2 ve 3 |
| Formasyon açısı | `psi = 35°` takipçiyi liderin önüne yerleştirir; arkada kalması için `psi = 180° ± 35°` gerekir | 3 |
| Sütun düzeni eşiği | V düzeni gövdelerle birlikte `N = 3` için `1.30 m`, `N = 5` için `2.44 m` yer kaplar; eşik `1.2 m` | 3 |
| Batarya eşiği | `INACTIVE` geçişi için sayısal değer tanımlı değil | 3 |
| Son yanaşma hızı | "Düşük hız" için sayısal değer tanımlı değil | 3 |
