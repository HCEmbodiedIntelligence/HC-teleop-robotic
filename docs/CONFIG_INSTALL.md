# 中间件配置和 systemd 安装

Debian 包使用服务账号的 `~/HC-teleop-config/`。默认账号是 `niic`，实际家目录由目标机的账号数据库决定。用 `sudo` 安装也不会使用安装人的家目录。包只配置中间件，硬件驱动、运动使能和现场标定仍由现场负责。

## 部署

先在目标机用 `getent passwd niic` 核实服务账号及家目录。账号必须存在、非 root，能在自己的家目录中创建文件。使用其他账号时，构建包时传入 `--service-user`，非标准家目录可另传 `--service-home /srv/robot`。指定的绝对目录需要预先存在且可由该账号写入。正式构建会核验原生组件和运动控制安装产物，缺失或版本不符会中止。

```bash
bash tools/packaging/build_deb.sh --service-user niic --build-native --build-motion
```

安装前停止录制，在设备可安全维护时执行 `sudo apt install ./具体的包文件.deb`。安装不会自动启动或重启中间件。首次部署检查下表后，在现场允许启动时执行 `sudo systemctl enable --now hc-teleop.service`。默认控制输出保持锁定。升级不会主动停服，运行中的旧进程要在安全维护窗口重启后才会切换版本。

## 站点目录

| 相对 `~/HC-teleop-config/` 的位置 | 作用 |
| --- | --- |
| `hc-teleop` | systemd 服务的环境参数，包括 ROS 域、认证、启动检查和录制开关。权限为 0600。 |
| `middleware/config.yaml` | 主机级配置。默认机型目录为 `../robots`，录制数据等 `../runtime/` 路径按中间件运行时目录解析。 |
| `robots/<机型>/` | 机型、控制、录制、运动控制参数与配套模型资源。 |
| `sensors.yaml` | 传感器选装与来源选择。模拟数据需要显式指定。 |
| `cpu_topology.env`、`shm_profile.xml` | 中间件的 CPU 分配和 Fast DDS 配置。硬件驱动共享目录不变。 |
| `local_state.yaml` | 指向 `state/local_state.yaml` 的入口，网页保存时可原子更新。 |
| `state/robot_overrides/` | 按机型保存的局部修改，升级时保留。 |
| `state/live.json` | 可选的平台绑定，可能包含密钥。原平台配置保留兼容读取。 |
| `systemd/` | 可编辑的主服务、四个 CPU slice 和实时权限 drop-in 源文件。 |
| `.factory-sha256.json` | 上一版出厂文件摘要，帮助升级时识别站点修改。请保留。 |

站点根目录及 `state/` 权限为 0700。日志、录制和转换数据仍由 `HC_TELEOP_RUNTIME_DIR` 管理，包默认使用 `/var/lib/hc-teleop-robotic`。请勿把整个站点目录加入代码仓库。

服务在切换为服务用户之后读取 `hc-teleop`。支持每行 `KEY=value`、单引号、双引号、反斜杠续行和独立注释行。变量和命令替换按字面值保留。请使用完整路径，勿写 `export`、`source` 或 Shell 代码。服务账号和配置根目录由安装元数据固定。以普通用户执行 `./run.sh teleop` 时会读取 `$HC_TELEOP_CONFIG_DIR/hc-teleop`，未指定目录时使用 `~/HC-teleop-config/hc-teleop`。命令行已传入的环境变量优先，原始参数完整保留。启动器设置 `HC_SITE_ENV_LOADED=1`，避免再次加载。

旧环境文件没有新参数时，服务默认采用 `HC_RECORDING_READINESS=1`、`HC_STARTUP_STABLE_SEC=10`、`HC_CONTROL_START_DISABLED=1`。可用 `HC_REQUIRED_SENSOR_TOPICS` 指定逗号分隔的必需话题。首次启用前请核对 `ROS_DOMAIN_ID`、机型、传感器来源及 `HC_AUTH_ENABLED`，只在受信任网络中关闭认证。

## 修改与生效

普通配置保存后，在安全窗口重启中间件。修改 CPU 分配并希望同步 systemd 约束时，可用服务账号重新渲染单元。下面的命令会覆盖站点中的四个 slice 和实时权限 drop-in，请先保存手改内容。

```bash
/opt/hc-teleop-robotic/tools/runtime/systemd/install_slices.sh \
  --render-dir "$HOME/HC-teleop-config/systemd" --service-unit hc-teleop.service
```

systemd 使用包内的 `/lib/systemd/system/hc-teleop.service` 和管理员确认的 `/etc/systemd/system/` 文件，根进程不解析家目录内的环境文件或服务软链接。修改 `systemd/` 后执行以下步骤。

1. 用 `sudo hc-teleop-units review` 检查完整差异，特别核对服务用户、启动命令、权限和依赖项。
2. 认可差异后执行审核输出的 `sudo hc-teleop-units apply <摘要>`。源文件或现有系统文件变化都会使旧摘要失效。工具仅同步明确列出的六个文件，不自动重启。
3. 用 `systemctl cat hc-teleop.service` 核对已生效的来源和覆盖层，在现场可安全重启时执行 `sudo systemctl restart hc-teleop.service`。自定义的系统级覆盖层继续优先于包内默认值。

服务异常退出后等待 10 秒再试，120 秒内最多启动 5 次。若触发限流，先用 `journalctl -u hc-teleop.service -b -n 100` 核对失败原因。修复后用 `sudo systemctl reset-failed hc-teleop.service` 清除失败状态，再在安全窗口启动。

## 升级、卸载和验证

升级首次迁移由 dpkg 管理的 `/etc/default/hc-teleop`。修改过的环境文件保留为 `.dpkg-bak`，新目录已有编辑时保留站点版本。原共享 CPU 和 DDS 文件只读取。旧环境里的 `FASTRTPS_DEFAULT_PROFILES_FILE` 若指向原共享或包内默认路径，迁移后指向站点的 `shm_profile.xml`，显式自定义路径保留。运行时目录里的 `local_state.yaml` 和 `robot_overrides/` 移入 `state/`，旧位置保留链接。预置时若 `state/local_state.yaml` 是精确指向旧运行时文件的直接链接，安装会先保留其内容并将新位置改为权限 0600 的常规文件，再将旧位置改为指向新文件的链接。若两处同时存在独立状态或链接异常，安装停止并提示路径，请先备份并核对。

升级只刷新与上版出厂摘要一致的文件。删除包会停用服务，并清理由审核工具创建且未被管理员再次编辑的系统单元。卸载和清除包均保留用户家目录、录制及现场数据。已有的管理员单元和硬件驱动配置由现场继续管理。

验证打包生命周期可在有 Bubblewrap、fakeroot、dpkg-dev 和 systemd 工具的构建机上运行以下命令。测试在隔离根文件系统里执行真实 dpkg 升级、离线启用服务、审核同步、重装、删除和清除，不会启动控制进程。缺原生库测试包仅供此项检查。

```bash
out="$(mktemp -d)"
bash tools/packaging/build_deb.sh --without-deps --allow-missing-native \
  --service-user niic --output-dir "$out"
bash tests/test_pr2_deb_lifecycle.sh "$out"/*.deb
```

## 运动控制版本核验

在源码目录执行 `git submodule update --init --recursive`，然后执行 `./bootstrap_colcon.sh build`。构建过程记录运动服务与接口提交，并保存本次运动节点的摘要。切换子模块版本后请重新构建。旧的未标记构建目录不能用于正式打包。

```bash
/usr/bin/python3 tools/runtime/verify_checkout.py --motion-install runtime/motion/install
```

使用自定义安装目录时传入该目录。正式包启动时还会核验打包后文件的摘要，并拒绝混用其他安装目录。上述校验只读，不会连接设备或使能关节。
