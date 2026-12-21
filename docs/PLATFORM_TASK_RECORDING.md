# 平台连接、任务录制与自动上传

平台接入依据平台仓库的 `docs/robot-ingest-onboarding-proposal.md` 和 `docs/robot-task-recording-proposal.md`：10 分钟链接、同组织有效任务、不增加任务指派、新连接默认自动上传。录制入口按用户要求保持直接可用：未选择任务时默认本地录制，任务设置自动保存并由网页与手柄共用。

## 部署

1. 平台先部署包含本次代码的后端，并按现有迁移流程执行 `python -m hc_data_platform.core.migrations upgrade-expand`。新增 `ingest/022_robot_connections.sql` 只增加连接票据与本地配置映射表，已有身份、凭据和归属不变。前端同步部署生成后的构建产物。
2. 机器人执行现有 `./install.sh` 安装更新后的依赖与上传客户端，然后使用原启动方式重启服务。录制和上传状态保存在原 `uploads.queue_directory`；未配置时默认相对配置目录的 `../runtime/upload_queue`。不要移动或删除此目录，也不要将它设在录制目录内。
3. 机器人实际配置来自正在使用的 `HC_ROBOT_NAME` / `robot_profiles.active` 和对应 profile、控制器 model、URDF；不需要操作员输入设备 ID、Token 或凭据路径。平台设备须启用并绑定已发布、资产可用的模型。配置或既有映射冲突时须修复配置。

## 操作

1. 平台打开“数据源 → 机器人接入”。新设备用“接入机器人”，已有设备用“查看接入详情”，点击“复制连接链接”。没有新增独立机器人接入页面。
2. 机器人页面进入“上传管理 → 平台连接与上传设置 → 连接设置”，粘贴完整连接链接，点击“连接”。服务兑换并保存凭据，页面自动取得任务。连接成功会显示机器人、平台和自动上传开关。
3. 平台创建进行中的任务并配置好数据集和区域。机器人在“上传管理”按任务名称选择，可搜索名称/编号、按项目筛选、分页或刷新。随后到“话题录制”选择话题并开始录制。页面可见时每 30 秒刷新任务，作业进度每 5 秒刷新。
4. 开始录制时提交所选任务，服务在同一临界区验证并保存本段平台、机器人、任务、归属和自动上传设置。录制时显示固定任务；切换浏览器窗口、后续选择及服务重启不会修改已记录的归属。
5. 停止录制后后台整理、校验封存和入队。上传、平台处理和质检分别显示。MCAP/both 模式上传原 MCAP；lerobot 模式上传转换完成的数据集。后台转换不阻止下一段录制。
6. 左手柄 X 开始录制、Y 结束录制，不需要额外启用或保存手柄设置。“上传管理”的任务选择自动保存，网页与手柄共用，服务重启后保留；未选择任务时默认录到本机，不需要先打开网页。已选择平台任务时，两个入口调用同一验证/快照逻辑，强制忽略话题频率不会跳过任务检查。设置保存失败时页面明确提示，继续使用原设置，不会悄悄改投其他任务。
7. 所有录制都先保存到本机。采集任务未选择时，表示本段不绑定任务、不自动上传，适合断网或暂未确定任务时使用；关联任务但关闭自动上传也会保存在本机。录制中断网不影响正在写入的数据；若已选平台任务，断网后开始新段可将任务置空。恢复网络后，在该条记录点击“选择任务后上传”或“另选任务上传”，不使用页面当前任务自动补绑。

## 恢复与兼容

- 首次兑换须在 10 分钟内完成。为恢复响应丢失，仅完全相同的随机连接请求 ID 和本地配置可在首次兑换后 24 小时内重取同一凭据；不能生成第二个凭据。普通连接不撤销其他凭据，管理员撤销后的凭据不能被重试复活。
- 已成功连接过的设备在断网、平台恢复或采集端重启后，无需再次使用连接链接。重新打开页面会自动验证保存的凭据，也可在“上传管理 → 平台连接与上传设置”的连接状态旁点击“重新连接”，立即验证并刷新任务及上传记录。重连保留已选任务、自动上传设置和正在录制的数据；只有首次连接、更换平台或凭据失效/被撤销时才需要新链接。
- 连接票据明文不写磁盘；服务只保存票据摘要与重试 ID。长期凭据单独存为 0600 文件；浏览器不持久保存，录制、封存、清单和日志不包含凭据。同平台/组织/身份的新连接更新同一个服务托管凭据引用，历史作业可以重试而不改任务。
- 旧连接保留原自动上传开关、有效凭据引用与队列。旧队列出现在上传列表，可直接重试。旧 `env:` 或外部文件凭据引用不自动改写；若这类凭据被管理员撤销，仍需维护其原引用。
- 任务关闭、取消、删除、跨组织或归属变化阻止新录制/新上传，源数据保留。已创建的上传会话按原身份和清单对账；不会把录制重投另一个任务。
- 录制未完整关闭时标为中断并保留源文件，不自动上传。完整停止后在整理、封存、入队任一步重启可恢复。历史 MCAP 必须能确认 profile 和采集时间；历史 LeRobot 还须保留对应源 MCAP。缺少证据的历史数据不自动推断归属。
- 已有封存或上传记录不可通过补选任务覆盖。被队列引用的本地文件禁止从普通录制列表删除，需在独立维护流程处理。
- 已同步到 main 的 5d23f05 上传集成；当前 main 没有自动分段会话入口；已覆盖现有 HTTP 和手柄入口。旧连续采集包队列保留并继续按原会话快照上传，没有移植 humanoid 的整套自动分段管理器。

## 后台进程与实时接收

停止录制后的封存、CRC64/SHA256 校验、MCAP＋MP4 转换及入队由 `hc-artifact-worker` 执行；网络上传及上传前后完整性校验由 `hc-upload-worker` 执行。两个进程按需启动并复用，各自串行执行任务，采用 `spawn`，不从已经运行的 ROS 多线程进程直接 fork。主进程只传文件路径和任务快照，不通过 IPC 复制录制文件。原有 MCAP 写入与 LeRobot 导出仍使用各自的进程。

Linux 后台工作进程使用 nice +10，BLAS/OpenMP 线程数限制为 1。X1L 在 12 核及以上主机上自动打包时，六路编码线程各自以 `SCHED_IDLE` 调度，默认每路一个编码线程。可用核取启动时继承的 CPU 集合与 `HC_RECORDING_CPUS`、`HC_MEDIA_CPUS`、`HC_SAFE_SYSTEM_CPUS` 的交集，再排除实时控制、支撑、关节数据和系统管理专用核。标准 X1L 使用 CPU 8–11，读包线程继续使用 CPU 11。没有可用核或无法降低调度优先级时，编码线程沿用原来的亲和性。X1、上传进程和 LeRobot 导出策略不变。

`HC_TRANSCODE_CPUS` 未设置或为 `auto` 时启用上述策略。显式设为 `11` 可恢复单核打包。原有 `HC_VIDEO_ENCODE_THREADS` 和 `HC_DEPTH_ENCODE_THREADS` 仍可分别指定编码线程数。进程启动时加载配置，运行中的打包进程不会自动重载。持续录制时需分别检查排队时长和实际打包时长，媒体核繁忙时后台转码会让出算力。

原有上传限速继续生效。`uploads.bandwidth_bytes_per_second` 默认 4 MiB/s，`uploads.read_bytes_per_second` 默认 16 MiB/s，封存首次校验也遵守读取上限。同一无线链路承载 VR 与上传时，可降低上传限速或将上传切换到有线链路；进程隔离不会隔离物理网络带宽。

MCAP＋MP4 转换直接读取源 MCAP，不额外预扫描源文件计算 CRC64 或 SHA256。重试按照录制身份复用已整理包，不再比对源文件摘要；已有包含 `source_sha256` 的包仍可复用。最终上传资产继续按平台契约计算和校验 SHA256/CRC64。

视频转换使用 MCAP 顺序记录读取，边读边编码，保留元数据、消息顺序及时间戳，避免索引读取器将所有 chunk 的图像消息先堆积到内存。内存随 chunk 和编码器缓存增长，不随整份源录制大小增长。

自动扫描跳过已经入队的产物，避免周期性读取所有历史大文件。显式入队、实际上传及提交前仍校验完整性，不复用未经核实的文件摘要。关闭上传先通知 worker 停止，遇到阻塞的请求时限时终止并回收进程；已接收分片仍按原上传 ID 对账恢复。服务关闭中被打断的封存保持 `finalizing` / `upload_pending`，下次启动继续；异常退出的工作进程在下一次任务时重建，失败产物保留源数据并提示重试。

`GET /api/uploads` 与平台连接状态的 `processes` 字段提供后台 PID、运行/忙碌状态及优先级。真机验收应分别观察 UDP `received`、`processed`、`processing_dropped`、ROS `/vrdata` 频率和接收间隔；总平均频率可能掩盖先停顿再集中处理的情况。

## 离线修复 X1L 头部相机外参

旧版 X1L 的 `/observation/cameras/head/extrinsics` 可能发布机械坐标系 `TBXJ_Link`。
在装有 ROS 2 Humble、NumPy、SciPy 和项目依赖的机器上，从项目根目录执行以下命令。无需启动节点。

```bash
source /opt/ros/humble/setup.bash
fixer=tools/diagnostics/fix_x1l_head.py
root=runtime/topic_recordings
# 默认只检查。可将通配符换成单条录制的名称。
/usr/bin/python3 "$fixer" "$root"/bundles/teleop_*
# 根据需要选择单文件或完整录包，分别另存到独立目录。
/usr/bin/python3 "$fixer" --out "$HOME/x1l-repaired/mcap" "$root"/.bundle_sources/teleop_*.mcap
/usr/bin/python3 "$fixer" --out "$HOME/x1l-repaired/bundles" "$root"/bundles/teleop_*
```

工具按录制元数据确认机型，逐帧比对同一时间戳的关节正运动学和头部外参。
`needs_fix` 表示需修正，`already_optical` 表示已经是光学坐标系，`corrected` 表示已另存并校验。
遇到 X1、帧名与姿态不一致、反馈缺失或目标已存在等情况会返回 `rejected`，继续处理其他输入，最后以非零状态退出。

修正只在相机局部坐标系右乘 `Rz(π)` 并将子帧改为 `eye_rgb_optical`，保留原平移、时间戳、腕部外参和图像数据。
完整录包要传入包含 `raw.mcap`、`session.json`、`manifest.json` 和 `videos/` 的目录。
工具校验视频和原清单，更新副本中 `raw.mcap` 的大小及校验值。副本保留原录制 ID，仅供离线使用，避免与原包重复入库。

## 验证范围

`tests/test_platform_task_recording.py` 使用真实 MCAP 覆盖 A/B 连续录制、重复启动、并发浏览器、断网、重启、凭据更新、历史补选和旧队列迁移。`tests/test_platform_end_to_end.py` 连接平台 HTTP 路由及内存对象存储，验证连接响应/提交响应丢失、分片不重复、跨组织拒绝和归属变更；通过 `HC_PLATFORM_SOURCE` 指向平台 `backend/src` 启用。

平台新增连接服务及 PostgreSQL 并发测试，另有数据源/接入回归、OpenAPI 契约和前端构建检查。机器人页面使用 jsdom 验证任务刷新、离线保留、锁定和历史补选。硬件运动、真实跨机 TLS/代理、实际对象存储及完整平台处理/质检链路仍需部署后的环境验收；模拟上传成功不代表质检通过。

## 本次交付记录（2026-10-20）

机器人最初重新获取远端后已与 main 同步；实施期间远端新增两个上传提交。本次先保留专用备份，再在干净工作区以 ff-only 同步至 `5d23f05`，随后逐文件衔接。原 humanoid 和子模块恢复记录仍在 `/home/hc_op/workspace/reports/hc-teleop-before-main-20261019-162944/recovery.json`；另保留 `hc-platform-task-before-main-20261020` stash，仅供恢复比对。

平台改动先在临时副本完成，再逐文件与最新工作区三方合并并核对哈希，已保留原数据源页面改造。写回前备份位于 `/tmp/hc-task-platform-before-apply-20261020`。未提交或推送代码，未重启实际机器人或平台服务。

主要文件：

| 仓库 | 文件 | 作用 |
| --- | --- | --- |
| 平台 | `robot_ingest/connections.py`、`connection_repository.py`、`connection_api.py` | 连接票据、设备映射、机器人任务接口 |
| 平台 | `robot_ingest/service.py`、`repository.py`、`core/app.py` | 上传归属复核、重放对账、凭据并发与鉴权 |
| 平台 | `migrations/ingest/022_robot_connections.sql` | 增量持久化表 |
| 平台 | `ConnectionLink.tsx`、`OnboardRobotDialog.tsx`、`RobotOnboardingTab.tsx` | 原数据源标签页与抽屉内的单链接入口 |
| 平台 | `openapi/robot_connections.yaml`、完整 OpenAPI、前端 generated 文件 | 接口契约与前端操作白名单 |
| 机器人 | `middleware/core/uploads/platform_connection.py`、`platform_api.py` | 本地连接服务、配置读取、任务列表、凭据管理 |
| 机器人 | `middleware/core/uploads/task_recording.py`、`topic_recorder.py`、`app.py` | 统一录制入口、固定归属、整理封存、恢复 |
| 机器人 | `static/platform_panel.js`、`static/app.js`、`static/index.html` | 选任务、上传列表、历史补选和三类状态 |
| 机器人 | `upload_client/humanoid_upload/artifacts.py`、`http.py` | 快照清单、匿名兑换与错误分类，保留最新 main 的代理修复 |

已运行验证：平台回归 101 项通过；合入实际仓库并衔接并发凭据改造后，61 项相关后端测试再次通过。最终独立 PostgreSQL 完整执行最新迁移（包含本次 022 和并发改造的 023），8 项数据库测试通过；两个实际仓库之间的 HTTP 端到端模拟录制测试通过。机器人最终相关回归 107 项和 4 项子测试通过；最后的连接保护专项 17 项通过。平台前端 14 项测试、类型检查、生产构建、54 项架构检查及 15 项 API 生成检查通过；机器人前端 14 项交互测试通过。

扩大运行旧 uploader 全套测试时，部分旧测试仍依赖仓库外 `/home/hc_op/workspace/openarm-data-integration-plan/g0` 样本和已不存在的 `python/humanoid_manager` 路径；这些环境依赖未伪造或跳过后宣称通过。自带连续包测试已改用仓库内 MP4 样本。硬件和完整质检链路不属于本次模拟数据验证结论。
