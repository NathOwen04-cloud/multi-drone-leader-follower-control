# Integrasi Sistem Kendali Multi Drone Berbasis Leader Follower dengan Kendali Lintasan Otonom

Source code Tugas Akhir Program Studi Teknologi Rekayasa Otomasi, Politeknik Manufaktur Bandung.

**Penulis:** Nathanael Owen Supriadi (NIM 222441016)

## Ringkasan

Repository ini berisi node ROS 2 (rclpy) untuk mengendalikan sistem multi drone berbasis arsitektur *leader-follower*, menggunakan Pixhawk 6C (PX4) sebagai *flight controller* dan Raspberry Pi 4 sebagai *companion computer*, terhubung melalui protokol MAVLink dan XRCE-DDS. Sistem mendukung kendali lintasan otonom (*circle*, *square*, *lemniscate*) baik untuk drone tunggal maupun formasi multi drone, dengan kendali PID *cascade* empat lapis (*Position, Velocity, Attitude, Rate Controller*) yang di-*tuning* menggunakan metode Ziegler-Nichols Tyreus-Luyben.

## Kebutuhan Sistem

- Ubuntu 22.04 dengan ROS 2 Jazzy
- PX4 Autopilot firmware pada Pixhawk 6C, dengan modul `uxrce_dds_client` aktif
- Workspace ROS 2 berisi paket [`px4_msgs`](https://github.com/PX4/px4_msgs) ter-*build* (`~/ros2_ws/install/setup.bash`)
- `rmw_cyclonedds_cpp` sebagai RMW implementation
- Python 3.10+ dengan paket pada `requirements.txt` (`pip install -r requirements.txt`)

## Perangkat Keras

Pixhawk 6C, Raspberry Pi 4 Model B, GPS M9N, motor brushless A2212, ESC (firmware SimonK) 30A, dongle WiFi (chipset Atheros AR9271), baterai LiPo 3S 4200 mAh 25C. Detail lengkap dan datasheet ada di lampiran KTI.

## Struktur Folder

```
config/     Konfigurasi topik XRCE-DDS (dds_topics_swarm_minimal.yaml) untuk membatasi
            topik yang di-bridge PX4 <-> ROS2, mengurangi beban bandwidth WiFi/DDS.
tools/      Script shell environment (swarm_env.sh) dan automasi trial pengujian
            (run_trajectory_trial_sim.sh, run_zn_trial_sim.sh).
src/
  single_drone_trajectory/   Node kendali lintasan untuk drone tunggal
                              (circle, square, lemniscate, eight, step response).
  multi_drone_trajectory/    Versi namespace dari node trajektori di atas untuk
                              drone master pada formasi multi drone.
  swarm_coordination/        Node koordinasi armada: arming bersama, takeoff/landing
                              terkoordinasi, dan logika follower (leader-follower).
  diagnostics/                Script uji koneksi ke Pixhawk slave sebelum pengujian penuh.
  analysis/                   Script analisis pasca-penerbangan: ekstraksi ROS2 bag,
                              perhitungan RMSE, damping ratio, dan identifikasi Ku/Tu
                              untuk tuning Ziegler-Nichols.
```

Penamaan `_v1`, `_v2`, `_ns` pada beberapa file merefleksikan iterasi pengembangan (versi lebih baru umumnya memperbaiki masalah timing/koordinasi dari versi sebelumnya) - dipertahankan seluruhnya untuk transparansi proses riset di KTI.

## Alur Penggunaan (ringkas)

1. `source tools/swarm_env.sh` di tiap terminal (laptop GCS) untuk mengatur `ROS_DOMAIN_ID`, RMW, dan interface WiFi ke jaringan Raspberry Pi.
2. Jalankan node arming (`src/swarm_coordination/swarm_arming_ns_v1.py`) untuk mem-*arm* kedua drone secara terkoordinasi.
3. Jalankan node takeoff (`src/swarm_coordination/swarm_takeoff_ns_v2.py`).
4. Jalankan node follower (`src/swarm_coordination/swarm_follower_ns.py`) pada drone *slave*, lalu node trajektori master (`src/multi_drone_trajectory/offboard_circle_v9_1A_master_ns.py` atau varian lain) pada drone *master*.
5. Setelah penerbangan, jalankan script pada `src/analysis/` terhadap ROS2 bag hasil rekaman untuk menghasilkan plot dan metrik (RMSE, *damping ratio*, dll).

**Peringatan keselamatan**: seluruh script mengasumsikan baling-baling terpasang saat pengujian nyata kecuali dinyatakan lain di docstring masing-masing file. Selalu siapkan RC sebagai kill-switch darurat, dan uji di lingkungan simulasi (SITL/Gazebo) terlebih dahulu sebelum penerbangan nyata.

## Referensi

Dokumentasi lengkap metodologi, hasil pengujian, dan analisis tersedia pada laporan Tugas Akhir "Integrasi Sistem Kendali Multi Drone Berbasis Leader Follower Dengan Kendali Lintasan Otonom", Politeknik Manufaktur Bandung, 2026.
