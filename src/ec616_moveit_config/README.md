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
| Execute | **假执行**：`moveit_simple_controller_manager` → `ec616_fake_traj_controller.py`（不改 URDF） |

规格：`arm-planner/docs/R8-MoveIt实现规划.md`、`arm-planner/docs/2026-11-30 待升级内容.md` **§7.12**。

## 坐标系注意

- Arm Planner 画布使用 `viz.mirror_y: true` 时，`demo.launch.py` 优先加载 `ec616_description/urdf/ec616_mirror_y.urdf`（`scripts/gen_mirror_y_urdf.py` 从 `ec616.urdf` 生成：origin/RPY/inertia 反射 + mesh `scale="1 -1 1"` + 轴 `-M·a`），障碍仍用规划系坐标，使 RViz 与画布左右一致。
- 对照以关节空间 `q`（rad）与是否穿墙为准；原始 CAD 导出保留为 `ec616.urdf`。
- `joint_offset_rad` 仅本仓 URDF 可视化换算；MoveIt 直接用 URDF 关节角 = API 规划系。

## 重要：不要用 Conda Python

ROS2 Foxy 的 `rclpy` 只适配系统 **Python 3.8**。若 shell 里是 `(base)` / miniconda 的 3.12，会出现：

`No module named 'rclpy._rclpy'` / `_rclpy.cpython-312-... isn't present`

先退出 conda，再跑 ROS：

```bash
conda deactivate          # 可多执行几次直到提示符无 (base)
hash -r
which python3             # 应是 /usr/bin/python3 → 3.8.x
```

或直接用下面的 **wrapper**（会自动 deactivate conda 并用 `/usr/bin/python3`）。

## 构建

```bash
conda deactivate 2>/dev/null || true
source /opt/ros/foxy/setup.bash
cd /home/ubuntu/autodl-tmp/ec616_moveit_ws
colcon build --symlink-install
source install/setup.bash
```

## 启动 move_group（无头默认）

```bash
conda deactivate 2>/dev/null || true
source /opt/ros/foxy/setup.bash
source /home/ubuntu/autodl-tmp/ec616_moveit_ws/install/setup.bash
ros2 launch ec616_moveit_config demo.launch.py use_rviz:=false
```

有显示器时可 `use_rviz:=true`。

## 验收脚本

固定起终点来自 `arm-planner` `robot_ec616.yaml` 的 `r5_demo_start_q` / `r5_demo_goal_q`；场景 AABB 与 `scene_ec616.yaml` 一致（table / wall_a / wall_b）。

**推荐（避开 conda）：**

```bash
# 终端 1：move_group（如上）
# 终端 2：
ros2 run ec616_moveit_config run_plan_r5_demo.sh --planning-time 10 --out /tmp/ec616_r5_moveit.json

# 对照 Arm Planner（需 :7050 已起）
ros2 run ec616_moveit_config run_compare_with_arm_planner.sh \
  --planner-base http://127.0.0.1:7050 \
  --out /tmp/ec616_r8_compare.json
```

等价手写（无 wrapper 时）：

```bash
conda deactivate; hash -r
source /opt/ros/foxy/setup.bash
source /home/ubuntu/autodl-tmp/ec616_moveit_ws/install/setup.bash
/usr/bin/python3 $(ros2 pkg prefix ec616_moveit_config)/lib/ec616_moveit_config/plan_r5_demo.py \
  --planning-time 10 --out /tmp/ec616_r5_moveit.json
```

失败时脚本会打印可区分原因：`TIMED_OUT` / `START_STATE_IN_COLLISION` / `GOAL_IN_COLLISION` / `PLANNING_FAILED` 等。

## 包内容

```text
ec616_description/     # package:// URDF + meshes（源自 arm-planner config/models/ec616）
ec616_moveit_config/   # SRDF、OMPL、joint limits、launch、scripts
```

## 明确不做

CHOMP/TrajOpt 全栈（R9）、动力学力矩（R7）、力控（R10）、产线认证（R11）、真机伺服、把 MoveIt 依赖写进 `arm-planner/requirements.txt`。
