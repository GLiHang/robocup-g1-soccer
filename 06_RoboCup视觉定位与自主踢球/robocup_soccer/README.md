# RoboCup G1 仿真足球赛

完整工作空间，新增 ROS 包 `soccer_robot`。运行流程见 **操作步骤.pdf**；数据采集和 YOLO11 训练见 **YOLO11_操作步骤.pdf**。

提供三种导航方式：`truth` 使用 Gazebo 位姿；`vision` 使用双相机 YOLO11、RGB-D 地标匹配和可选 EKF；`relative` 直接使用视觉估计的机器人相对足球/球门位置计算站位。目标球门位于场地 +X 方向。向下倾斜的 normal 相机参与近处足球观测和场地线提取，俯视 overview 相机只用于观察、录像。

控制过程：球后站位 → 对准 → 前行步态触球 → 等待足球越过球门线。沿用原 G1 12 自由度模型和步态策略，补全脚掌碰撞体、对准右脚中心线，依靠真实脚球碰撞推动足球；未训练专用大幅摆腿射门策略。`scene_setup.py` 只在暂停场景启动时设置足球初始位置；任务运行期间不移动足球模型、不施加外力。

| 文件 | 功能 |
| --- | --- |
| src/soccer_robot/scripts/visual_localizer.py | RGB-D 几何、双相机融合、球门柱匹配和场地线 ICP |
| src/soccer_robot/python/soccer_robot/geometry.py | 场地图、SE(2) 匹配、球后站位和绕球路径 |
| src/soccer_robot/scripts/leg_odometry.py | 足端运动学与 IMU 里程计 |
| src/soccer_robot/scripts/pose_ekf.py | 视觉和足端里程计融合 |
| src/soccer_robot/scripts/ball_kicker.py | 接近、对准、触球、等待进球及数据中断停车 |
| src/soccer_robot/scripts/referee.py | 脚球接触记录和球门线判定 |
| src/soccer_robot/config/control.yaml | 站位、速度、触球持续时间和尝试次数 |
| training / datasets | 训练入口、权重、训练记录和数据集 |
| validation | 实际仿真记录和几何验证 |

视觉节点、足端里程计和 EKF 不订阅 Gazebo 位姿。裁判读取真值用于进球判定；验证脚本读取真值计算误差，不回传导航。相对视觉方式也接收裁判的完成信号。

场地存在 180° 对称歧义，地图视觉路线用启动参数的初始位姿确定地标对应关系，以定位/里程计预测作为后续匹配初值。它不是任意朝向的全局绑架恢复。相对视觉方式需要起步时能看见足球和攻击球门。数据过期、暂停仿真或大幅倾斜会停止自主运动。

源码和模型均为实际文件；压缩包不含 build、devel 和 .venv。解压后按 PDF 编译并重新配置推理环境。

已记录的五次验证：默认真值、右侧真值、默认视觉不启用 EKF、左侧视觉启用 EKF、默认相对视觉，均发生脚球接触并完成进球。每个场景各测试一次，记录见 validation/results.json，视频见 media。取消、暂停停车和暂停时拒绝启动的检查也已通过。

发布包已实际解压到独立目录并完成干净编译；soccer_robot、soccer_training 均能被 rospack 找到，启动文件解析通过。校验记录见 validation/release_check.json，源码 SHA256 清单见 CONTENTS.sha256。
