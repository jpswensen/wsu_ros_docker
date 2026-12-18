# Vendored apt signing keys

Dearmored (binary) keyrings used by the Dockerfile so that builds never fetch a
key from the network. Both were fetched from their upstream source and their
fingerprints verified on 2026-12-16.

| file | signs | fingerprint | expires |
|---|---|---|---|
| `ros-snapshots-archive-keyring.gpg` | `http://snapshots.ros.org/<distro>/<date>/ubuntu` | `4B63 CF8F DE49 746E 98FA 01DD AD19 BAB3 CBF1 25EA` | **2027-06-01** |
| `ros-archive-keyring.gpg` | live `http://packages.ros.org/ros2/ubuntu` | `C1CF 6E31 E6BA DE88 68B1 72B4 F42E D6FB AB17 C654` | 2030-06-01 |

* The snapshot key is only needed **while building**; the finished image does not
  contain it. A rebuild after 2027-06-01 needs a renewed key
  (`curl -fsSL "https://keyserver.ubuntu.com/pks/lookup?op=get&search=0x4B63CF8FDE49746E98FA01DDAD19BAB3CBF125EA" | gpg --dearmor -o keys/ros-snapshots-archive-keyring.gpg`,
  then check `gpg --show-keys --with-fingerprint keys/ros-snapshots-archive-keyring.gpg`).
* The live key stays in the image (`/usr/share/keyrings/ros-archive-keyring.gpg`) so
  students can `sudo apt update && sudo apt install ros-jazzy-...` later.
  Source: https://raw.githubusercontent.com/ros/rosdistro/master/ros.key
