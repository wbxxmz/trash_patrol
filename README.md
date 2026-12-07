# trash-patrol

机器人自主垃圾巡检系统。当前处于 M1 仿真验证阶段。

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

- ROS 2 Humble
- Gazebo 11、Nav2、slam_toolbox、gazebo_ros

每个新终端先加载环境：

```bash
source /opt/ros/humble/setup.bash
```

## 命名

- 仓库 / 目录 / 单元 / 脚本：`trash-patrol`
- ROS 节点 / 话题 / 服务前缀：`trash_patrol`（ROS 2 名称不允许连字符）

## 分支

- `main`：主干，当前只放占位
- `dao-hang`：导航开发分支

## 约束

- 不使用 sudo，不改 `/etc/systemd/system`、`/opt/ros`、平台目录。
- 依赖只装项目 `venv/`，不做全局 `pip` / `apt` / `npm -g`。
- 新增服务、端口、依赖、环境改动先登记 `docs/CHANGELOG.md`，文件改动登记 `改动清单.md`。
