# trash-patrol

机器人自主垃圾巡检系统。M1 仿真验证已完成，当前处于 M2 真机基础阶段（经平台 REST 适配）。

## 目录

| 目录 | 用途 |
| --- | --- |
| `src/` | 源码 |
| `config/` | 参数配置（限速、话题、坐标系等） |
| `deploy/systemd-user/` | 用户级 systemd 单元 |
| `scripts/` | 启停、平台就绪检查、环境复原 |
| `docs/` | 方案、阶段文档、变更日志 |
| `run/` | PID / 锁（不入库） |
| `logs/` | 本项目日志（不入库） |
| `venv/` | 项目虚拟环境（不入库） |
| `models/` | 模型 / 资源（不入库） |

## 环境

开发机（本机，构建与适配层运行）：

- Ubuntu 22.04 LTS、ROS 2 Humble
- Gazebo 11、Nav2、slam_toolbox、gazebo_ros —— 仅用于 M1 仿真回归

每个新终端先加载环境：

```bash
source /opt/ros/humble/setup.bash
```

真机（厂商整机，M2 起）：

- QCS6490，ROS Foxy + 平台 Nav2 / 3D SLAM（不属本仓库）
- 平台 REST 网关 `:9090`；本仓库只经 REST 对接，不重建图、不下发 `cmd_vel`

## 命名

- 仓库 / 目录 / 单元 / 脚本：`trash-patrol`
- ROS 节点 / 话题 / 服务前缀：`trash_patrol`（ROS 2 名称不允许连字符）

## 分支

- `main`：主干，含 M1 仿真与 M2 适配层
- `dao-hang`：导航开发分支（本地保留）

## 约束

- 不使用 sudo，不改 `/etc/systemd/system`、`/opt/ros`、平台目录。
- 依赖只装项目 `venv/`，不做全局 `pip` / `apt` / `npm -g`。
- 新增服务、端口、依赖、环境改动先登记 `docs/CHANGELOG.md`，文件改动登记 `改动清单.md`。
