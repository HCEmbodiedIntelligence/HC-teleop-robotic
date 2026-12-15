# ROS 2 DDS Kernel & FastDDS Transport Tuning

## 1. Install Kernel UDP & IPv4 Fragment Sysctls

Ubuntu defaults (`~208 KiB` socket buffers, `4 MiB` fragment threshold, `30s` fragment timeout) drop multi-camera RGB + `16UC1` depth frames under `rmw_fastrtps_cpp`.

```bash
sudo bash tools/deploy/ros2_dds_tuning/install_sysctl.sh
```

Verify active values and UDP drop counters after capture:

```bash
sysctl net.core.rmem_max net.core.rmem_default net.core.wmem_max net.core.wmem_default net.ipv4.ipfrag_time net.ipv4.ipfrag_high_thresh
nstat -az Udp*
```

## 2. Optional FastDDS Profile (`~/shm_profile.xml`) for Physical Teleop

Check your wired robot interface IP (`ip -4 addr`), copy the example profile, and uncomment/set your wired robot-subnet IP alongside `127.0.0.1`:

```bash
cp tools/deploy/ros2_dds_tuning/shm_profile.xml.example ~/shm_profile.xml
# Edit ~/shm_profile.xml to add your wired robot NIC IP in <interfaceWhiteList>
```

`run.sh` automatically picks up `~/shm_profile.xml` in `teleop` mode while leaving `simulation` mode on `ROS_LOCALHOST_ONLY=1`. Never replace this with `tools/deploy/hc_x1_camera_dds/camera_bridge_transport.xml`.

## 3. Rollback

```bash
sudo rm -f /etc/sysctl.d/10-hc-ros2-dds.conf
sudo sysctl --system
rm -f ~/shm_profile.xml
```
