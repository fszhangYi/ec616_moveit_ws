# EC616 MoveIt2 / OMPL（Arm Planner R8）

Elite **EC616** 第一套 MoveIt2 配置包（**ROS2 Foxy**），与同级仓库 `arm-planner` 的自研规划栈对照，**不**替换产品 GUI。

| 项 | 值 |
|----|-----|
| OS | Ubuntu 20.04 Focal |
| ROS2 | Foxy（`/opt/ros/foxy`） |
| MoveIt2 | apt `ros-foxy-moveit` 2.2.3 |
| 工作空间 | `/home/ubuntu/autodl-tmp/ec616_moveit_ws` |
| tip link | `Link6`（法兰） |
| 默认规划器 | OMPL `RRTConnect` |
| 真机 | **不做**（无 `TT_add_joint`） |

规格：`arm-planner/docs/R8-MoveIt实现规划.md`、`arm-planner/docs/2026-11-30 待升级内容.md` **§7.12**。

## 坐标系注意

- Arm Planner 画布/录像可能使用 `viz.mirror_y: true`；**本包 RViz / MoveIt 不做 mirror_y**。
- 对照只比关节空间 `q`（rad）与是否穿墙，不要无标注混用左右镜像截图。
- `joint_offset_rad` 仅本仓 URDF 可视化换算；MoveIt 直接用 URDF 关节角 = API 规划系。

## 构建

```bash
source /opt/ros/foxy/setup.bash
cd /home/ubuntu/autodl-tmp/ec616_moveit_ws
colcon build --symlink-install
source install/setup.bash
```

## 启动 move_group（无头默认）

```bash
source /opt/ros/foxy/setup.bash
source /home/ubuntu/autodl-tmp/ec616_moveit_ws/install/setup.bash
ros2 launch ec616_moveit_config demo.launch.py use_rviz:=false
```

有显示器时可 `use_rviz:=true`。

## 验收脚本

固定起终点来自 `arm-planner` `robot_ec616.yaml` 的 `r5_demo_start_q` / `r5_demo_goal_q`；场景 AABB 与 `scene_ec616.yaml` 一致（table / wall_a / wall_b）。

```bash
# 终端 1：move_group（如上）
# 终端 2：
ros2 run ec616_moveit_config plan_r5_demo.py --planning-time 10 --out /tmp/ec616_r5_moveit.json

# 对照 Arm Planner（需 :7050 已起）
ros2 run ec616_moveit_config compare_with_arm_planner.py \
  --planner-base http://127.0.0.1:7050 \
  --out /tmp/ec616_r8_compare.json
```

失败时脚本会打印可区分原因：`TIMED_OUT` / `START_STATE_IN_COLLISION` / `GOAL_IN_COLLISION` / `PLANNING_FAILED` 等。

## 包内容

```text
ec616_description/     # package:// URDF + meshes（源自 arm-planner config/models/ec616）
ec616_moveit_config/   # SRDF、OMPL、joint limits、launch、scripts
```

## 明确不做

CHOMP/TrajOpt 全栈（R9）、动力学力矩（R7）、力控（R10）、产线认证（R11）、真机伺服、把 MoveIt 依赖写进 `arm-planner/requirements.txt`。
