# 变更日志（CHANGELOG）—— trash-patrol

> 规范依据：[开发文档 §10](../开发文档.md#L449-L471)（先记录后执行、随代码入库、与版本标签对齐）
> 记录范围：新增常驻服务、端口/单元、依赖、环境变量、系统级操作、交接。文件级改动见 [改动清单](../改动清单.md)。
> 只追加、不删除历史条目；修复记录追加在末尾。

## [2026-12-07] v0.1.0 —— M1 仿真验证

### 新增

- ROS 2 包 `trash_patrol_interfaces`：契约消息/服务（IF-03/05/06/08/09/10）
  - 原因：冻结三方接口定义，供导航、机械臂、编排联调
  - 影响面：仅本项目；纯 DDS，无网络端口
  - 回滚：删除 `src/trash_patrol_interfaces/` 并重新 `colcon build`
- ROS 2 包 `trash_patrol_sim`：Gazebo 世界、差速底盘、地图、Nav2 参数
  - 回滚：删除 `src/trash_patrol_sim/`
- ROS 2 包 `trash_patrol_nav`：`nav_manager`（`goto/status/stop`、状态机）
  - 回滚：删除 `src/trash_patrol_nav/`
- ROS 2 包 `trash_patrol_arm_mock`：机械臂测试桩
  - 回滚：删除 `src/trash_patrol_arm_mock/`
- 脚本 `scripts/trash-patrol-ctl.sh`：`start/stop/restart/status/logs`，用户级手动启停，默认不开机自启
  - 回滚：`./scripts/trash-patrol-ctl.sh stop`
- 脚本 `scripts/test-sim.sh`、`scripts/sim_regression.py`：四场景回归，`BAG=1` 可附带 rosbag

### 服务与端口

- 无新增常驻服务，无新增监听端口，无 systemd 单元（M1 全部由 `ctl.sh` 手动启停）
- ROS 2 通信使用默认 `ROS_DOMAIN_ID=0`，仅本机

### 依赖

- 无新增 pip / apt 依赖；使用系统既有 ROS 2 Humble 与 Gazebo 11.10.2
- 系统用户级 Python 包保持基线 120 个不变（见 [环境基线](环境基线.md)）

### 环境改动

- 本机 `~/.gazebo` 由断链修复为本地目录（原因：Gazebo 首次启动失败；回滚：删除该目录）
- 未修改全局 `PATH` / `PYTHONPATH`，未修改 `~/.bashrc`，未使用 `sudo`

### 验证

- `./scripts/trash-patrol-ctl.sh start` → `status` 三角色「运行中」；再次 `start` 全部跳过（幂等）
- `./scripts/trash-patrol-ctl.sh stop` → `pgrep -af 'gzserver|nav2_|nav_manager|arm_mock'` 为空
- `ITERATIONS=10 ./scripts/test-sim.sh` → `result.json`：`passed=true`（40/40、0 碰撞、峰值 0.25 m/s）
- `BAG=1 ITERATIONS=1 ./scripts/test-sim.sh` → rosbag 9.1 MiB / 116.3 s / 9918 条

### 已知问题（不隐藏）

- `RECOVERING` 状态未显式驱动；`E1002/E1003/E1005` 无触发路径；`error_code` 为 `uint16`（契约待会签）。详见 [M1 §4.5](阶段/M1-仿真验证.md#L193-L203)
- `CP-M1-06/07/08/10/11` 与 `E1`～`E5` 缺独立证据，详见 [M1 回归记录 §5](test/M1-仿真回归记录.md)

## [未发布] —— M3 机械臂真机（arm 分支）

### 新增

- ROS 2 包 `trash_patrol_arm`：机械臂真机实现，对接 IF-08/09/10，驱动天轶2.5左臂抓取
  - 原因：M3 机械臂真机开发，替代 `trash_patrol_arm_mock` 测试桩
  - 影响面：仅本项目；纯 DDS，无网络端口
  - 当前状态：仅接口层模板（`arm_node.py`），内部抓取逻辑 TODO；真机依赖（`ros2_bridge_msgs` / `robotiq_2f85`）暂未在 `package.xml` 声明（仅本机 Jazzy+xos 有，团队 Humble 环境无，避免团队 build 挂）
  - 回滚：删除 `src/trash_patrol_arm/` 并重新 `colcon build`

### 服务与端口

- 无新增常驻服务，无新增监听端口，无 systemd 单元

### 依赖

- 无新增 pip / apt 依赖（真机依赖暂不声明，见上）

### 环境改动

- 无

### 验证

- `python3 -m py_compile arm_node.py` 通过
- `colcon build --packages-up-to trash_patrol_arm` 通过
- 接口层冒烟：待补（启动节点 + 手动 `ros2 topic pub /trash_patrol/nav/arrived` 验证 ready/grasp_result 链路）

## [未发布] —— 模板

```markdown
## [YYYY-MM-DD] vX.Y.Z —— <阶段/主题>

### 新增 / 修改
- <服务名或文件>（端口、单元路径、环境变量）
  - 原因：
  - 影响面：
  - 回滚：

### 环境改动
- <改动内容与作用域>

### 验证
- <命令> → <预期输出>

### 故障修复（如有）
- 现象 / 根因 / 处置 / 遗留项
```
