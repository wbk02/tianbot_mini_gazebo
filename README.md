# Tianbot Mini 仿真

ROS 2 Jazzy / Gazebo Harmonic。支持旧款 Mini 1 和白色 Mini 2，使用各自的本机 URDF、网格和传感器外参。模型编号属于机械车型。

## 构建与启动

在 Ubuntu 24.04 的独立 Jazzy 终端执行。以下 ROS 域与 Gazebo partition 用于本机仿真，多个仿真会话应分别选择空闲的域和 partition。

~~~bash
cd ~/projects/tianbot_mini_sim_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select tianbot_mini_sim --symlink-install
source install/local_setup.bash
export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp GZ_PARTITION=tianbot_mini_sim_local
unset ROS_STATIC_PEERS
# 本机 WSLg 使用软件渲染，保留 WSLg 的 DISPLAY。
export LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=4
~~~

每次选择一条启动命令。默认世界为带一个测距参考物的空场。按需加 gui:=true 打开 Gazebo GUI。

~~~bash
ros2 launch tianbot_mini_sim simulation.launch.py model:=mini1 name:=mini1
ros2 launch tianbot_mini_sim simulation.launch.py model:=mini2 name:=mini2
ros2 launch tianbot_mini_sim simulation.launch.py model:=mini1 name:=mini1 model2:=mini2 name2:=mini2
ros2 launch tianbot_mini_sim simulation.launch.py world:=room_mini model:=mini1 name:=mini1
~~~

可用 x、y、yaw 和 x2、y2、yaw2 改出生点，单位 m 和 rad。asset_root 默认指向本机 ~/projects/tianbot-mini-v1.5/develop，也可指向包含 tianbot_mini_ros2 和 tianbot_mini2 两个资产目录的位置。每个资产目录需要模型 Xacro、meshes 和 config/geometry.yaml。

Gazebo 发布仿真时间、轮积分里程计、GPU 雷达、IMU、驱动轮关节状态和物理引擎实体位姿。ROS 接口为 /clock 和每车 /cmd_vel、/odom、/scan、/imu、/joint_states、/ground_truth。TF 共用 /tf 和 /tf_static，每车使用不同 frame 前缀。DiffDrive 独占 odom 到 base_link 变换，RSP 发布 base_link 以下的关节和外参。/ground_truth 表示 Gazebo 世界坐标中的实体位姿，联调时用于对照轮积分误差。

速度接口使用 geometry_msgs/msg/Twist。结束手动驾驶时发布零速度，本包直接桥接到 Harmonic DiffDrive，裸速度输入退出后 DiffDrive 可能保留最后一条指令。已验证路径使用显式零速、跟随反馈超时及 Nav2 的速度链路。

## ABC Swarm

在同一隔离环境加载本机已经构建并含 mini2_follow.py 的 ABC Swarm Jazzy overlay。

~~~bash
source ~/projects/abc_swarm_jazzy_ws/install/local_setup.bash
ros2 launch tianbot_mini_sim simulation.launch.py model2:=mini2 follow:=true
~~~

启动入口将 Gazebo 世界实体位姿转为 sim_world 下独立的 sim_body TF，将 Mini 1 的轮里程计及这些物理位姿交给 ABC Swarm，并把其计算速度接到 Mini 2。测试程序向 /abc_swarm_sim/follower/permit 发布仿真许可；跟随使用 Gazebo /clock。重跑整条验证见 test/run_case.sh follow。

## 室内建图和导航

在同一隔离域中启动 room_mini 的单车仿真。建图端使用 SLAM Toolbox，扫描、里程计和 TF 都来自仿真。

~~~bash
ros2 launch tianbot_mini_sim room_stack.launch.py mode:=mapping name:=mini1
~~~

用仿真车移动探索，调用 /slam_toolbox/save_map 保存地图。结束建图并重启相同出生点，然后加载保存的地图。该入口将 AMCL 的初始位置设为地图坐标 (0, 0, 0)，对应本包验收使用的建图起点和相同重启位置。导航客户端向 /navigate_to_pose 提交 map 坐标下的目标。

~~~bash
ros2 launch tianbot_mini_sim room_stack.launch.py mode:=navigation name:=mini1 map:=/absolute/path/room_map.yaml
~~~

## 资产、许可和物理近似

- Mini 1 复用本机 tianbot_mini_ros2 的 robot.urdf.xacro 及外参。源仓库基线 abfa19ee，使用的本机 URDF 和配置含工作树内容，实际输入见证据目录的 asset-sha256.txt。
- Mini 2 复用 tianbot_mini2 的 mini2.urdf.xacro 及外参，内容与本地交付快照 49caaf5c 匹配。其右轮轴在仿真中转为与左轮统一的正转语义。两车均使用圆柱轮胎碰撞、抬高的包络盒和低摩擦球形支点。
- Mini 1 轮半径 0.02236 m、轮距 0.1078 m。Mini 2 轮半径 0.02224 m、轮距 0.1365 m，按现有 CAD 碰撞直径和轮胎中心估算。这些值用于仿真。Mini 1 空场实测存在约 0.15 rad 的实体与轮里程计转角偏差。
- 本地车模资产的许可字段为 TODO，通过 asset_root 引用，分发前须取得对应许可。
- 室内世界改编自 [tianbot/tianbot_mini_gazebo](https://github.com/tianbot/tianbot_mini_gazebo/tree/37fe8b27d81e607eba2a59e25b98b77a94ee61ab) 的 worlds/room_mini.world，按 GPLv3 提供。保留墙体布局和已有碰撞几何，删除 Classic GUI 与保存状态，改用 Harmonic 材质。缺失外观网格使用碰撞几何显示，缺失网格碰撞的方块、桶、垃圾桶及圆柱使用近似几何。worlds/migrate_room.py 和迁移后的 SDF 随源码提供。

从工作区根目录运行验收脚本，输出写入 evidence/。室内地图使用各自的车型生成。

~~~bash
for case in mini1 mini2 dual follow; do
  bash src/tianbot_mini_sim/test/run_case.sh "$case" || break
done
bash src/tianbot_mini_sim/test/run_room.sh collision
bash src/tianbot_mini_sim/test/run_room.sh mapping mini1
bash src/tianbot_mini_sim/test/run_room.sh navigation mini1
bash src/tianbot_mini_sim/test/run_room.sh mapping mini2
bash src/tianbot_mini_sim/test/run_room.sh navigation mini2
~~~
