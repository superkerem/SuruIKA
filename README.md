# Çoklu Mobil Robotlarda Merkeziyetsiz Lider Seçimi, Ortak Haritalama ve Otonom Navigasyon

Ankara Üniversitesi Bilgisayar Mühendisliği bitirme projesi. ROS 2 Jazzy, Webots R2025a, Ubuntu 24.04 (WSL2).

Robotlar merkezi bir bilgisayar olmadan aralarında lider seçer, gördükleri engelleri ortak haritada birleştirir ve formasyon halinde hedefe gider. Görev RViz2 içindeki panelden yönetilir.

## Sıfırdan kurulum

### 1. Gerekli programlar

| Program | Not |
|---|---|
| Windows 10/11 üzerinde WSL2 ve Ubuntu 24.04 | PowerShell'de `wsl --install -d Ubuntu-24.04`. Doğrudan Ubuntu 24.04 de olur |
| [Webots R2025a](https://github.com/cyberbotics/webots/releases/tag/R2025a) | WSL kullanılıyorsa **Windows'a** kurulur. Başka sürüm kullanmayın |
| [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) | Ubuntu içine kurulur: `ros-jazzy-desktop` ve `ros-dev-tools` |

Bundan sonraki bütün komutlar Ubuntu terminalinde çalıştırılır.

### 2. Projeyi indirme

```bash
sudo apt update
sudo apt install -y git python3-dev
git clone https://github.com/superkerem/SuruIKA.git ~/ros2_ws
cd ~/ros2_ws
git clone --recurse-submodules --branch 2025.0.1 https://github.com/cyberbotics/webots_ros2.git src/webots_ros2
```

### 3. Bağımlılıklar ve derleme

```bash
source scripts/env.sh sim
sudo rosdep init
rosdep update
rosdep install --from-paths src/swarm_* src/webots_ros2/webots_ros2_{msgs,importer,driver} --ignore-src -y
colcon build --packages-select webots_ros2_msgs webots_ros2_importer webots_ros2_driver
source scripts/env.sh sim
colcon build --symlink-install --packages-select-regex 'swarm_.*'
```

`sudo rosdep init` daha önce çalıştırıldıysa hata verir, bu hata önemsizdir.

### 4. Çalıştırma

```bash
cd ~/ros2_ws
source scripts/env.sh sim
ros2 launch swarm_bringup swarm.launch.py robots:=3
```

Webots ve RViz2 açılır. RViz2'nin solundaki **Görev** panelinde durum `Hazır` olunca **Başlat** düğmesine basın. Kapatmak için terminalde `Ctrl+C` yeterlidir. Önce 3 robotla deneyin; 7 ve 10 robot bilgisayarı epey zorlar.

Her yeni terminalde önce `source scripts/env.sh sim` çalıştırılmalıdır.

### Sorun çıkarsa

| Belirti | Çözüm |
|---|---|
| `Webots R2025a bulunamadi` | Webots başka klasördeyse: `export WEBOTS_HOME="/mnt/c/.../Webots"`, ardından `source scripts/env.sh sim` |
| Webots açılıyor, robotlar bağlanmıyor | Windows güvenlik duvarı Webots için izin isterse onaylayın ve yeniden başlatın |
| `Package 'swarm_bringup' not found` | Derleme bitmemiş veya `source scripts/env.sh sim` çalıştırılmamış |
| Robotlar başkasının robotlarına karışıyor | Aynı ağda iki kişi çalışıyorsa her biri farklı numara seçsin: `export SWARM_DOMAIN_ID=38`, ardından `source scripts/env.sh sim` |
| Robotlar çok yavaş veya takılıyor | `robots:=3` ile deneyin, diğer programları kapatın |

## Güncelleme ve testler

```bash
cd ~/ros2_ws
git pull
source scripts/env.sh sim
colcon build --symlink-install --packages-select-regex 'swarm_.*'
source scripts/env.sh sim
colcon test --packages-select-regex 'swarm_.*' --return-code-on-test-failure
colcon test-result --all
```

Testler birkaç dakika sürer, son satırda `0 errors, 0 failures` yazmalıdır. `src/webots_ros2`, `build/`, `install/` ve `log/` depoya girmez.

`scripts/env.sh` ROS 2 ortamını yükler, Webots R2025a'yı bulur ve `ROS_DOMAIN_ID=37` ayarlar. Keşif aralığı `SUBNET` olmalıdır: `LOCALHOST` kipinde yaklaşık 33 süreçten sonrası birbirini bulamaz ve 7 robotluk görev başlamaz.

## Aşamalar

| Aşama | İçerik | Durum |
|---|---|---|
| 1 | Git/CI, `swarm_interfaces`, `swarm_bringup` parametreleri | Tamamlandı |
| 2 | `swarm_sim` ve tek robot testi | Tamamlandı |
| 3 | Çekirdek algoritmalar ve 5 düğüm | Tamamlandı |
| 4 | `swarm_ground_station`, çoklu robot, `launch_testing` | Tamamlandı |
| 5 | `swarm_experiments`, `swarm_analysis`, `swarm_firmware` | Bekliyor |

## Tam görev

```bash
ros2 launch swarm_bringup swarm.launch.py robots:=3 density:=0.1 seed:=1
```

Webots'u, sürücüleri, her robot için 5 düğümü, yer istasyonunu ve RViz2'yi açar. Görev, paneldeki **Başlat** düğmesiyle başlar.

| Panel | İşi |
|---|---|
| Hedef `x`, `y` | Elle yazılır veya üstteki **Publish Point** aracıyla haritadan seçilir. **Panoyu hedefle** varış panosuna döner |
| Algoritma | A* veya D* Lite |
| Başlat | Bütün robotlar hazırsa görevi başlatır |
| ACİL DURDUR / DEVAM ET | Robotları durdurur, ikinci basışta devam ettirir |
| Sıfırla | Robotları durdurur, haritayı ve görevi siler, Webots'ta robotları başlangıç yerlerine alır |

Varış onayı panoya tamponla değerek verilir. Panonun olmadığı bir hedefte robotlar oraya gider ama görevi tamamlayamaz; panel bunu uyarır. Gerçek robotlarda **Sıfırla** düğmesine basmadan önce robotlar elle başlangıç yerlerine konmalıdır.

| Argüman | Varsayılan | Anlamı |
|---|---|---|
| `rviz` | `true` | Harita ve görev paneli |
| `autostart` | `false` | Panele basmadan, robotlar hazır olunca başlatır |
| `ground_station` | `true` | Yer istasyonu düğümleri |
| `webots` | `true` | `false` ise Webots ve sürücüler açılmaz |

Diğer argümanlar aşağıdaki simülasyon tablosuyla aynıdır. Ekransız tam koşu:

```bash
ros2 launch swarm_bringup swarm.launch.py robots:=5 gui:=false rviz:=false autostart:=true
```

Panelin kullandığı servisler terminalden de çağrılabilir:

```bash
ros2 service call /ground_station/stop std_srvs/srv/SetBool "{data: true}"
ros2 service call /ground_station/stop std_srvs/srv/SetBool "{data: false}"
ros2 service call /ground_station/reset std_srvs/srv/Trigger
ros2 service call /ground_station/start swarm_interfaces/srv/StartMission "{position: {x: 8.95, y: 0.0}, algorithm: astar}"
```

Webots gerektirmeyen tümleştirme testi `colcon test` ve CI içinde çalışır. `test/kinematic_world.py` robotların sürücü katmanını taklit eder; 3 robotla konu ve QoS eşleşmesi, başlatma, acil durdurma, tamamlama ve sıfırlama denetlenir.

Üç robotla acil durdurma, yer istasyonu kesintisi ve varış testi (Webots gerekir):

```bash
launch_test src/swarm_bringup/test/simulation_swarm_mission.py
```

## Yazılım yapısı

Çekirdek modüller `rclpy` içermez; `*_node.py` dosyaları yalnızca konu, zamanlayıcı ve parametre bağlantısını yapar. Çekirdek testleri ROS 2 kurulu olmayan bir Python'da da çalışır (`pytest`, `numpy` ve `pyyaml` yeterlidir):

```bash
export PYTHONPATH=$(printf 'src/swarm_%s:' common perception coordination planning mission control)
python3 -m pytest $(ls src/swarm_{common,perception,coordination,planning,mission,control}/test/test_*.py | grep -v ros_contract)
```

| Paket | Çekirdek modüller | Düğüm |
|---|---|---|
| `swarm_common` | `grid.py`, `angles.py`, `types.py` saf Python; `node.py` (QoS, parametre) ve `runner.py` ROS 2 yardımcıları | yok |
| `swarm_perception` | `ekf.py`, `occupancy.py` | `perception_node` |
| `swarm_coordination` | `membership.py`, `election.py`, `formation.py`, `guidance.py`, `coordinator.py` | `coordination_node` |
| `swarm_planning` | `planning_grid.py`, `astar.py`, `dstar_lite.py`, `route_manager.py` | `planning_node` |
| `swarm_mission` | `state_machine.py`, `station.py` | `mission_node` |
| `swarm_control` | `tracking.py`, `potential_field.py`, `progress.py`, `controller.py` | `control_node` |
| `swarm_ground_station` | `mission_desk.py`, `scene.py`; RViz2 paneli `mission_panel.cpp` | `ground_station_node`, `display_node` |

## Yalnızca simülasyon

```bash
ros2 launch swarm_bringup simulation.launch.py robots:=3 density:=0.1 seed:=1
```

| Argüman | Varsayılan | Anlamı |
|---|---|---|
| `robots`, `density`, `algorithm`, `seed` | `1`, `0.1`, `astar`, `1` | Senaryo parametreleri |
| `arena` | `sim` | `sim`: 20 × 20 m, `field`: 6 × 6 m |
| `scenario` | boş | Var olan bir senaryo dizini; verilirse yenisi üretilmez |
| `output` | `/tmp/swarm_scenarios` | Üretilen senaryoların yeri |
| `gui`, `mode` | `true`, `realtime` | Başsız ve hızlı koşu için `gui:=false mode:=fast` |

Launch dosyası yalnızca simülasyonu ve `/robot_N` sürücülerini başlatır; robotlar `/robot_N/cmd_vel` komutu bekler. Komut `0.3 s` kesilirse robot durur.

Yalnızca senaryo üretmek için:

```bash
ros2 run swarm_sim generate_scenario --robots 5 --density 0.2 --seed 7 --output results/scenarios
```

Her senaryo dizini `world.wbt`, `SwarmRobot.proto` ve `scenario.yaml` dosyalarını içerir. Ölçülmüş saha düzeni `--arena field --layout duzen.yaml` ile verilir:

```yaml
obstacles:
  - {x: 0.2, y: 0.4, length: 0.6, width: 0.4, yaw: 0.3}
```

Webots içinde tek robot testi (Webots kurulu olmalıdır, bu yüzden CI ve `colcon test` kapsamında değildir):

```bash
launch_test src/swarm_bringup/test/simulation_single_robot.py
```

### Modelde şartnamede olmayan değerler

| Değer | Seçim |
|---|---|
| Tekerlek yarıçapı, tekerlek aralığı | `0.0325 m`, `0.128 m` |
| Azami açısal hız | `2.0 rad/s` |
| ToF menzili ve gürültüsü | `4.0 m`, ölçümün `%1`'i |
| Sensör yayın hızı, simülasyon adımı | `20 Hz`, `10 ms` |
| Batarya | `58600 J`, başlangıç doluluğu tohumla `%70`–`%100` |
| Kutu kenarı | `sim`: `0.8`–`2.0 m`, `field`: `0.4`–`0.8 m` |
| Varış panosu genişliği | `sim`: `4.0 m`, `field`: `1.5 m` |

IMU ve enkoder gürültüsüzdür; IMU açısal hızı, yayın aralığının ortalamasıdır. Dünya koordinatlarının merkezi sahanın ortasıdır. Engeller robot sayısından bağımsızdır; aynı tohum ve yoğunluk her `N` için aynı engelleri üretir.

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
| `/mission/reset` | `std_msgs/Empty` | `RELIABLE` |
| `/ground_station/station` | `geometry_msgs/PointStamped` | `RELIABLE`, `TRANSIENT_LOCAL` |
| `/ground_station/map` | `nav_msgs/OccupancyGrid` | `RELIABLE`, `TRANSIENT_LOCAL` |
| `/ground_station/markers` | `visualization_msgs/MarkerArray` | `RELIABLE` |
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

Robotun kendi içindeki konular (`/robot_N/` altında, `RELIABLE`):

| Konu | Tip | Yön |
|---|---|---|
| `mission_state` | `swarm_interfaces/MissionState` | Görev → koordinasyon, planlama, kontrol |
| `formation_target` | `geometry_msgs/PoseStamped` | Koordinasyon → kontrol |
| `formation_lag` | `std_msgs/Float32` | Koordinasyon → kontrol; liderde en geride kalan takipçinin hatası |
| `approach_target` | `geometry_msgs/PoseStamped` | Görev → kontrol ve diğer robotların görev düğümleri |
| `planning_active` | `std_msgs/Bool` | Planlama → görev |
| `stall_time` | `std_msgs/Float32` | Kontrol → görev |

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

## Tasarım kararları

| Konu | Uygulama |
|---|---|
| Formasyon açısı | `psi = 180° ± 35°`; `psi = 35°` takipçiyi liderin önüne yerleştirirdi |
| Sütun düzeni | Koridor `1.2 m` altına inince başlar, `2 s` boyunca `1.4 m` üstünde kalınca biter. `formation.adaptive_corridor_width: true` eşiği robot sayısına göre büyütür |
| Gizli formasyon noktası | Nokta engel arkasındaysa takipçi, liderin geçtiği izi sürer |
| Liderin beklemesi | Takipçiler geride kaldıkça lider yavaşlar (`motion.lag_*`) |
| Karşılaşan robotlar | Sağdan geçer; lider ve formasyonda öndeki robot önceliklidir |
| Güvenlik freni | İleri hızı sıfırlar; dönmeye ve geri çekilmeye izin verir |
| Son yanaşma | Fren ve panonun itmesi kapalıdır. Hız önce `0.25 m/s`, son `0.5 m`'de `0.1 m/s` olur; `2.0 m` mesafe `0.1 m/s` ile `20 s` sınırına sığmaz |
| Panodaki yerler | Pano `0.35 m` aralıklı yerlere bölünür, her robot ayrı bir yere yanaşır |
| Sıkışma | `3 s` ilerleyemeyen takipçi, arkası boşsa geri çıkar. Lider `5 s`'de önündeki hücreleri engel işaretler (`/swarm/map_updates`, `SOURCE_LOCAL_MINIMUM`), yeniden planlar ve ancak o zaman geri çıkar. `10 s`'de robot pasif olur |
| Dar geçit | `0.25 m` şişirmeyle yol yoksa `relaxed_inflation_radius` (`0.15 m`) denenir |
| Batarya eşiği | `battery_low_threshold: 0.2` |

## Açık konular

| Konu | Sorun | Aşama |
|---|---|---|
| Yoğun engel | `rho = 0.30` dünyalarında robotlar dar geçitlerde birbirini kilitleyebiliyor | 5 öncesi |
| Kalabalık sürü | 10 robotla bazı robotlar başlangıçta sıkışıp pasif olabiliyor, kalanlar görevi bitiriyor | 5 öncesi |
| Hızlı kipte eşzamanlama | `mode:=fast` simülasyonu düğümleri beklemez; düğümler geç kalırsa sonuçlar bilgisayar hızına bağlı olur | 5 |
