# TB3 Explorer: Eksplorasi Otonom + SLAM + Patroli Nav2

Final Project Robotika (topik **A. Autonomous Navigation**). TurtleBot3 Waffle di Gazebo Harmonic:

1. **Fase 1, Eksplorasi:** robot menjelajah world kustom sendiri (node `explorer`, tanpa teleop) sambil SLAM Toolbox membangun peta.
2. **Fase 2, Patroli:** Nav2 memakai peta hasil Fase 1, lalu node `patrol` mengirim robot ke beberapa waypoint secara berulang.

## Video Demo

[![Preview demo robot: Fase 1 menjelajah, lalu Fase 2 patroli](docs/preview_demo.gif)](video_demo.mp4)

Preview di atas tanpa suara dan dipercepat 15x. Klik gambarnya untuk membuka [video demo lengkap dengan penjelasan (3 menit)](video_demo.mp4).

## Pembagian Tugas (9 Anggota — Paralel & Merata)

Proyek ini dipecah menjadi **9 modul independen dengan kepemilikan file yang terpisah** sehingga seluruh anggota dapat bekerja secara paralel dengan beban teknis yang setara dan minim konflik Git.

| # | Peran | Anggota (Nama / NRP) | File Eksklusif | Tanggung Jawab Utama |
|---|---|---|---|---|
| **1** | **Infrastructure & Gazebo Bringup** | _Muhammad Dayyan Ghazanfar Latief (5054241036)_ | `package.xml`, `setup.py`, `setup.cfg`, `launch/sim.launch.py` | Setup package ROS 2, dependensi, build system, launch Gazebo Harmonic + spawn TurtleBot3 Waffle + verifikasi bridge (`/clock`, `/tf`, `/scan`, `/cmd_vel` `TwistStamped`), dan integrasi PR tim. |
| **2** | **World Generator & Geometry QA** | _Rakha Makarim (5054251010)_ | `worlds/gen_gudang.py`, `worlds/gudang.sdf`, `worlds/validate_world.py` | Merancang world gudang 8×8 m (5 zona, rak, conveyor, kantor, loading, pilar, dock) dan membuat validator geometri otomatis (tinggi halangan $\ge 0.3\text{ m}$ untuk LiDAR, area spawn `(0,0)` aman, lorong $\ge 1.0\text{ m}$). |
| **3** | **LiDAR Perception & Safety Layer** | _Daffa Aufa Afif (5054251022)_ | `tb3_explorer/lidar_perception.py`, `test/test_lidar_perception.py` | Pemrosesan `/scan`: filter `range_min`/`range_max`/NaN, ekstraksi 4 sektor (`front`, `left`, `right`, `rear` termasuk *wrap-around* $\pm 180^\circ$), lapisan pengaman `apply_safety`, dan unit test sensor. |
| **4** | **Exploration State Machine** | _Sitti Aminah (5054241041)_ | `tb3_explorer/explorer_logic.py`, `test/test_explorer_logic.py` | Logika murni state machine (`FORWARD`, `WALL_FOLLOW` kontrol P + penyesuaian kecepatan belok, `TURN` histeresis, `RECOVERY` mundur aman & balik arah putar) beserta unit test lengkap tanpa ROS. |
| **5** | **Explorer Node & Telemetry** | _Jylan Annisa Mumtaza Syidana (5054241031)_ | `tb3_explorer/explorer.py`, `config/explorer.yaml` | Node ROS 2 `explorer`: menghubungkan `/scan` → modul #3 & #4 → publikasi `TwistStamped` ke `/cmd_vel` & `/explorer/state`, *graceful stop* saat `Ctrl+C`, logging jarak & jumlah recovery, serta tuning parameter di Gazebo. |
| **6** | **SLAM & Mapping (Fase 1)** | _Hisbullah Rafi Dzaky & (5054231002)_ | `config/slam.yaml`, `launch/explore.launch.py`, `maps/` | Konfigurasi `slam_toolbox`, integrasi launch Fase 1 (`sim` + `slam_toolbox` + `rviz2` + `explorer`), menjalankan pemetaan penuh hingga seluruh ruangan terpetakan rapi, dan menyimpan peta `maps/gudang.yaml` & `.pgm`. |
| **7** | **Nav2 & Localization Tuning (Fase 2)** | _Vincent Valentino (5054251016)_ | `config/nav2.yaml`, `launch/patrol.launch.py` | Konfigurasi Nav2 khusus gudang (AMCL `laser_max_range: 3.5`, tuning `inflation_radius: 0.35` agar lolos pintu 1.0 m & lorong 1.1 m, `enable_stamped_cmd_vel: true`), launch Fase 2, dan uji lokalisasi/navigasi manual di RViz. |
| **8** | **Patrol Mission & Waypoints** | _Belvany Virginia Kenetta Setiawan (5054241011)_ | `tb3_explorer/patrol_utils.py`, `tb3_explorer/patrol.py`, `config/patrol.yaml` | Node misi patroli berbasis `nav2_simple_commander`, validasi parameter & waypoint, penentuan 5 koordinat zona + `initial_pose`, penanganan goal ditolak, timeout, dan pembatalan aman saat `Ctrl+C`. |
| **9** | **Integration QA, Benchmark & Docs** | _Shabrina Sarayati (5054241009)_ | `test/test_patrol_utils.py`, `scripts/benchmark_check.py`, `README.md`, `docs/` | Unit test `patrol_utils`, skrip QA/verifikasi otomatis (`benchmark_check.py`), pengujian end-to-end Fase 1 & Fase 2, pencatatan metrik performa (waktu, recovery, success rate patroli), dan dokumentasi final + screenshot demo. |

### Alur Kerja Paralel (3 Gelombang)

```mermaid
flowchart LR
    subgraph G1["Gelombang 1 — Kerja Paralel (Semua 9 Anggota)"]
        direction TB
        M1["#1 Infra & Bringup<br/>package.xml, setup.py, sim.launch.py"]
        M2["#2 World & QA<br/>gen_gudang.py, gudang.sdf, validate_world.py"]
        M3["#3 LiDAR & Safety<br/>lidar_perception.py + unit test"]
        M4["#4 State Machine<br/>explorer_logic.py + unit test"]
        M5["#5 Explorer Node<br/>explorer.py, explorer.yaml"]
        M6["#6 SLAM & Fase 1<br/>slam.yaml, explore.launch.py"]
        M7["#7 Nav2 & Fase 2<br/>nav2.yaml, patrol.launch.py"]
        M8["#8 Patrol Mission<br/>patrol_utils.py, patrol.py, patrol.yaml"]
        M9["#9 QA & Docs<br/>test_patrol_utils.py, benchmark_check.py, README"]
    end

    subgraph G2["Gelombang 2 — Integrasi Fase 1 (Eksplorasi + SLAM)"]
        direction TB
        I1["Integrasi Simulasi + Explorer<br/>(#1 + #2 + #3 + #4 + #5)"]
        I2["Pemetaan Penuh & Simpan Peta<br/>maps/gudang.yaml + .pgm (#6)"]
        I1 --> I2
    end

    subgraph G3["Gelombang 3 — Integrasi Fase 2 (Nav2 + Patroli + QA)"]
        direction TB
        I3["Tuning Nav2 & Uji Patroli 5 Waypoint<br/>(#7 + #8)"]
        I4["Uji End-to-End, Benchmark & Final Docs<br/>(#9 + #1)"]
        I3 --> I4
    end

    M1 --> I1
    M2 --> I1
    M3 --> I1
    M4 --> I1
    M5 --> I1
    M6 --> I2
    I2 --> I3
    M7 --> I3
    M8 --> I3
    M9 --> I4
```

* **Gelombang 1 (Tanpa saling tunggu):** semua 9 anggota langsung coding & menjalankan unit test masing-masing berdasarkan kontrak topic/fungsi yang sudah disepakati.
* **Gelombang 2 (Fase 1):** `#1–#5` menyatukan simulasi + `explorer`, lalu `#6` menjalankan SLAM Toolbox hingga seluruh ruangan terpetakan dan merilis `maps/gudang.yaml` + `maps/gudang.pgm`.
* **Gelombang 3 (Fase 2 & QA):** `#7` dan `#8` menjalankan serta menyetel Nav2 + patroli memakai peta dari `#6`, ditutup dengan verifikasi end-to-end dan dokumentasi oleh `#9` bersama `#1`.

---

## Arsitektur & Flowchart Sistem

### 1. Alur Data Sistem (Fase 1 → Fase 2)

```mermaid
flowchart TD
    GZ["Gazebo Harmonic<br/>World: gudang.sdf + TurtleBot3 Waffle"]

    subgraph F1["Fase 1: Eksplorasi Otonom & SLAM (explore.launch.py)"]
        direction TB
        LP["#3 lidar_perception.py<br/>Filter range_min/max + 4 sektor"]
        EL["#4 explorer_logic.py<br/>State machine eksplorasi"]
        SF["#3 apply_safety<br/>Proteksi sisi kiri/kanan & belakang"]
        EX["#5 explorer.py<br/>Publish /cmd_vel & /explorer/state"]
        SLAM["#6 slam_toolbox<br/>Mapping online async"]
        SAVE["map_saver_cli<br/>Simpan peta"]

        LP --> EL --> SF --> EX
        SLAM -->|"/map"| SAVE
    end

    MAP[("maps/gudang.yaml & .pgm")]

    subgraph F2["Fase 2: Lokalisasi & Patroli Nav2 (patrol.launch.py)"]
        direction TB
        NAV["#7 Nav2 Stack<br/>map_server + AMCL + Planner + Controller"]
        PAT["#8 patrol.py + patrol_utils.py<br/>Waypoint dari config/patrol.yaml"]

        PAT -->|"Action: NavigateToPose"| NAV
        NAV -->|"Feedback & TaskResult"| PAT
    end

    GZ -->|"/scan"| LP
    GZ -->|"/scan, /tf, /odom"| SLAM
    EX -->|"/cmd_vel (TwistStamped)"| GZ
    SAVE --> MAP
    MAP --> NAV
    GZ -->|"/scan, /tf, /odom"| NAV
    NAV -->|"/cmd_vel (TwistStamped)"| GZ
```

### 2. Flowchart State Machine `explorer`

```mermaid
flowchart TD
    START(["Tick setiap 0.1 s (/scan diterima)"]) --> SEC["Ekstrak 4 sektor: front, left, right, rear<br/>(filter range_min..range_max & NaN)"]
    SEC --> CHK_REC{"State == RECOVERY?"}

    CHK_REC -- Ya --> CHK_REAR{"elapsed < recovery_time<br/>dan rear >= 0.35 m?"}
    CHK_REAR -- Ya --> ACT_BACK["Mundur: -0.5 * forward_speed"]
    CHK_REAR -- Tidak --> FLIP["Balik turn_dir (-turn_dir)<br/>Masuk state TURN"]
    FLIP --> CHK_TURN

    CHK_REC -- Tidak --> CHK_TURN{"State == TURN?"}
    CHK_TURN -- Ya --> CHK_TO{"elapsed > turn_timeout?"}
    CHK_TO -- Ya --> GO_REC["recoveries += 1<br/>Masuk state RECOVERY<br/>Mundur -0.5 * forward_speed"]
    CHK_TO -- Tidak --> CHK_HYST{"front < 1.5 * safe_distance?"}
    CHK_HYST -- Ya --> ACT_TURN1["Putar di tempat<br/>angular = turn_dir * turn_speed"]
    CHK_HYST -- Tidak --> GO_FWD1["Masuk state FORWARD"]
    GO_FWD1 --> CHK_FRONT

    CHK_TURN -- Tidak --> CHK_FRONT{"front < safe_distance?"}
    CHK_FRONT -- Ya --> PICK["Pilih sisi lebih lega:<br/>turn_dir = +1 jika left >= right else -1<br/>Masuk state TURN"]
    PICK --> ACT_TURN2["Putar di tempat<br/>angular = turn_dir * turn_speed"]

    CHK_FRONT -- Tidak --> CHK_WALL{"right < wall_detect?"}
    CHK_WALL -- Ya --> ACT_WALL["Masuk/tetap WALL_FOLLOW<br/>Kontrol P (wall_distance - right)<br/>Skala kecepatan maju saat belok tajam"]
    CHK_WALL -- Tidak --> ACT_FWD["Masuk/tetap FORWARD<br/>Maju lurus: forward_speed, 0.0"]

    ACT_BACK --> SAFETY
    GO_REC --> SAFETY
    ACT_TURN1 --> SAFETY
    ACT_TURN2 --> SAFETY
    ACT_WALL --> SAFETY
    ACT_FWD --> SAFETY

    SAFETY["apply_safety()<br/>Tahan mundur jika rear < 0.35 m<br/>Tahan belok ke sisi < 0.35 m"] --> PUB(["Publish /cmd_vel (TwistStamped) & /explorer/state"])
```

**Ringkasan State:**

| State | Kondisi masuk | Aksi |
|---|---|---|
| `FORWARD` | jalan lega, tidak ada dinding kanan | maju |
| `WALL_FOLLOW` | dinding kanan < `wall_detect` | maju (kecepatan menyesuaikan belok) + kontrol P menjaga jarak `wall_distance` |
| `TURN` | halangan depan < `safe_distance` | putar di tempat ke sisi yang lebih lega |
| `RECOVERY` | `TURN` lebih lama dari `turn_timeout` (terjebak) | mundur `recovery_time` detik (berhenti dini jika belakang terhalang), balik arah putar, lalu `TURN` |

## Struktur

```
src/tb3_explorer/
├── tb3_explorer/
│   ├── lidar_perception.py # (#3) filter LaserScan, 4 sektor, safety layer
│   ├── explorer_logic.py   # (#4) logika murni state machine (tanpa ROS)
│   ├── explorer.py         # (#5) node ROS: /scan -> logika -> /cmd_vel
│   ├── patrol_utils.py     # (#8) utilitas validasi waypoint & kuaternion (tanpa ROS)
│   └── patrol.py           # (#8) node ROS: waypoint -> Nav2
├── launch/
│   ├── sim.launch.py       # (#1) Gazebo + world gudang + spawn robot
│   ├── explore.launch.py   # (#6) Fase 1: Sim + SLAM + RViz + Explorer
│   └── patrol.launch.py    # (#7) Fase 2: Sim + Nav2 + Patrol
├── worlds/
│   ├── gen_gudang.py       # (#2) generator world: edit tata letak di sini
│   ├── gudang.sdf          # (#2) world kustom 8 x 8 m (DIBUAT dari gen_gudang.py)
│   └── validate_world.py   # (#2) validator geometri SDF (tinggi LiDAR & clearance spawn)
├── config/
│   ├── explorer.yaml       # (#5) parameter explorer
│   ├── slam.yaml           # (#6) pengaturan SLAM Toolbox
│   ├── nav2.yaml           # (#7) pengaturan Nav2 khusus gudang
│   └── patrol.yaml         # (#8) waypoint patroli
├── maps/                   # (#6) peta hasil SLAM disimpan di sini
├── scripts/
│   └── benchmark_check.py  # (#9) skrip QA: jalankan semua test & cek kesiapan proyek
└── test/
    ├── test_lidar_perception.py  # (#3) unit test sensor & safety layer
    ├── test_explorer_logic.py    # (#4) unit test state machine
    └── test_patrol_utils.py      # (#9) unit test utilitas patroli
```

## World: Gudang Logistik

![Denah gudang](docs/denah_gudang.png)

Arena 8 x 8 m dengan 5 zona berwarna di lantai: **Dock charging** (titik spawn), **Area rak** (2 rak berisi kardus, lorong 1.1 m), **Area produksi** (conveyor), **Ruang loading** (tumpukan peti), dan **Ruang kantor** (meja + monitor). Ada juga 2 pilar penyangga. Kelima zona ini sekaligus jadi waypoint patroli di Fase 2.

Ubah tata letak lewat `worlds/gen_gudang.py`, lalu generate ulang dan validasi:
```bash
cd ~/robotika_ws/src/tb3_explorer
python3 worlds/gen_gudang.py
python3 worlds/validate_world.py
```
Jangan lupa, kalau tata letak berubah, peta harus dibuat ulang (Fase 1) dan waypoint di `config/patrol.yaml` dicek lagi.

## Dependensi

Ubuntu 24.04 + **ROS 2 Jazzy** + **Gazebo Harmonic**.

```bash
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz \
  ros-jazzy-turtlebot3 ros-jazzy-turtlebot3-simulations \
  ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-simple-commander python3-colcon-common-extensions
```

## Build

```bash
cd ~/robotika_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

## Menjalankan

### Fase 1: Eksplorasi + pemetaan
```bash
ros2 launch tb3_explorer explore.launch.py
```
Robot mulai jalan sekitar 8 detik setelah Gazebo terbuka. Pantau peta di RViz. Kalau peta sudah lengkap, simpan dari terminal lain:
```bash
source ~/robotika_ws/install/setup.bash
ros2 run nav2_map_server map_saver_cli -f ~/robotika_ws/src/tb3_explorer/maps/gudang
```
Lalu tutup launch (Ctrl+C) dan **build ulang** supaya peta ikut ter-install:
```bash
cd ~/robotika_ws && colcon build --symlink-install
```

Pakai teleop alih-alih explorer (misalnya untuk merapikan peta):
```bash
ros2 launch tb3_explorer explore.launch.py auto_explore:=false
ros2 run turtlebot3_teleop teleop_keyboard   # terminal lain
```

### Fase 2: Patroli otonom
```bash
ros2 launch tb3_explorer patrol.launch.py
```
Ganti peta: `map:=/path/ke/peta.yaml`. Waypoint diubah di `config/patrol.yaml`. Koordinat titik bisa dicari dengan tombol **Publish Point** di RViz, lalu `ros2 topic echo /clicked_point`.

### Pantau state explorer
```bash
ros2 topic echo /explorer/state
```

## Uji Logika & QA (tanpa ROS / Gazebo)
Jalankan seluruh unit test, validator world, dan cek konfigurasi sekaligus:
```bash
cd ~/robotika_ws/src/tb3_explorer
python3 scripts/benchmark_check.py
```
Atau jalankan masing-masing test secara terpisah:
```bash
python3 test/test_lidar_perception.py
python3 test/test_explorer_logic.py
python3 test/test_patrol_utils.py
python3 worlds/validate_world.py
```

## Hasil Pengujian & Benchmark

Pengujian end-to-end dilakukan pada **Ubuntu 24.04 (WSL2) + ROS 2 Jazzy + Gazebo Harmonic**.

### 1. Verifikasi Otomatis (`scripts/benchmark_check.py`)

| Pemeriksaan | Modul | Hasil |
|---|---|---|
| Validasi geometri `gudang.sdf` | #2 | PASS |
| Unit test LiDAR perception (`test_lidar_perception.py`) | #3 | PASS |
| Unit test Explorer state machine (`test_explorer_logic.py`) | #4 | PASS |
| Unit test Patrol utils (`test_patrol_utils.py`) | #8 / #9 | PASS |
| Kelengkapan konfigurasi (`explorer`, `slam`, `nav2`, `patrol`) | #5–#8 | PASS (4/4) |
| Ketersediaan peta Fase 1 (`maps/gudang.yaml`) | #6 | PASS |
| Cakupan waypoint patroli di peta | #8 / #9 | PASS |

### 2. Pengujian End-to-End Fase 1 (Eksplorasi Otonom + SLAM)

| Metrik | Hasil |
|---|---|
| Durasi eksplorasi (log) | 12 menit 49 detik (769 s) |
| Jumlah `RECOVERY` | 0× (tidak pernah terjebak) |
| Kualitas peta SLAM | Dinding luar lurus & utuh, ruang Bunker dan 3 rak terpetakan rapi |

### 3. Pengujian End-to-End Fase 2 (Patroli Otonom Nav2)

Misi: **8 waypoint × 2 putaran = 16 target** (`Penerimaan → Bunker → Masuk_Lorong_1 → Keluar_Lorong_1 → Lorong_2 → Pengemasan → Pengiriman → Dock`).

| Putaran | Waypoint Tercapai | Durasi | Gagal / Batal / Ditolak |
|---|---|---|---|
| Putaran 1 | 8 / 8 | 5 menit 58 detik (357,8 s) | 0 / 0 / 0 |
| Putaran 2 | 8 / 8 | 5 menit 48 detik (348,0 s) | 0 / 0 / 0 |
| **Total / Rata-rata** | **16 / 16 (100%)** | **11 menit 46 detik** (~5 m 53 d / putaran) | **0 / 0 / 0** |

## Troubleshooting
- **Robot tidak bergerak padahal `/cmd_vel` ada isinya:** di Jazzy, TurtleBot3 memakai `geometry_msgs/TwistStamped`. Cek dengan `ros2 topic info /cmd_vel -v`.
- **Error `TURTLEBOT3_MODEL`:** jalankan `export TURTLEBOT3_MODEL=waffle` (launch sudah mengisi default `waffle`).
- **Patrol diam di "Setting initial pose":** pastikan `maps/gudang.yaml` ada dan sudah di-build ulang, dan `initial_pose` sama dengan titik spawn.
- **Gazebo berat / lag:** tutup aplikasi lain. GUI Gazebo bisa ditutup, simulasi tetap jalan di server.

## Screenshot

### Rute Patroli (8 Waypoint)
![Rute patroli](docs/rute_patroli.png)

### Hasil Verifikasi QA (`benchmark_check.py`)
![Hasil QA benchmark_check.py](docs/qa_benchmark.png)

### Fase 1: Peta SLAM di RViz
![Peta SLAM di RViz](docs/fase1_peta_rviz.png)

### Fase 2: Patroli Otonom Nav2 (Gazebo, RViz & Log Hasil)
![Robot patroli di Gazebo](docs/gazebo_gudang.jpg)
![Patroli Nav2 di RViz](docs/fase2_patroli_rviz.jpg)
![Log hasil patroli 16/16 sukses](docs/fase2_patroli_log.png)

## Kredit
Node `explorer` dikembangkan dari ide obstacle avoider di
[DaffaAufaAfif/TurtleBot](https://github.com/DaffaAufaAfif/TurtleBot), dengan tambahan state machine, wall following, recovery, safety layer, parameter, dan integrasi SLAM/Nav2.
