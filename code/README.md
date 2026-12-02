# 机器人代码入库说明

本目录用于存放 ROSLander 机器人与比赛相关代码。当前已完成资料整理，代码按“原赛项参考包 + 冰超新任务包”组织。

## 目录规划

```text
code/
├── competition/              # 原“智能安全赛—复合智能体”功能包（参考/复用）
│   ├── config/
│   ├── launch/
│   ├── scripts/navigation_transport/
│   └── src/
├── deploy/                   # 部署脚本与颜色阈值
│   ├── install.sh
│   └── lab_config.yaml
├── competition_deploy.zip    # 完整部署包（含动作组、wheel）
├── bingchao_mission/         # 冰超新任务包（待建）
└── README.md
```

## 现有功能包结构（competition）

```text
competition/
├── CMakeLists.txt / package.xml
├── config/                   # 标定、move_base、TEB、costmap
├── launch/                   # 运动学、麦克风、RViz、include
├── scripts/navigation_transport/
│   ├── position_correction_pick.launch   # 主启动
│   ├── voice_control_navigation.py       # 主状态机 + 导航点
│   ├── detect/get_tags.py                # AprilTag
│   ├── calibration_position/             # 底盘颜色对齐
│   ├── shape_recognition/                # 形状识别 + 夹取
│   ├── core_pick/                        # 核心区计数/夹取
│   ├── common/action_group_runner.py     # .d6a 动作组
│   └── tools/debug_blue.py               # 蓝色识别诊断
└── src/search_kinematics_solutions_node.py  # 机械臂正/逆解
```

## 二进制资源

完整部署包 `code/competition_deploy.zip` 已入库；以下二进制仍保留在 zip 内，未单独展开：

- `ActionGroups/navigation_pick.d6a`（SQLite 动作组）
- `pkgs/dt_apriltags-3.1.7-py3-none-manylinux2014_aarch64.whl`（离线依赖）

它们保留在 `code/competition_deploy.zip` 内，按《部署操作文档》安装到机器人：

```bash
# 动作组
cp ActionGroups/*.d6a /home/ubuntu/software/arm_pc/ActionGroups/
# 离线依赖
sudo pip3 install --no-index --find-links=pkgs dt-apriltags
```

## 代码入库检查清单

- [ ] ROS 版本（Melodic / Noetic）
- [ ] 主控型号（Jetson Nano / Orin Nano）
- [ ] 依赖列表
- [ ] 一键启动命令
- [ ] 关键 topic / service / action
- [ ] TF 树与坐标系
- [ ] 相机/机械臂标定文件
- [ ] 底盘参数
- [ ] 已知问题

## Git 约定

- `main`：可运行、可演示的稳定版本。
- `feature/<name>`：单个功能开发。
- `test/<name>`：低温/冰面测试分支。

## 不要提交

- `build/`、`install/`、`log/`
- `.env`、SSH 私钥、Wi-Fi 密码、账号 token
- 含个人信息的报名表、身份证号、手机号
- 大体积 rosbag / 视频（用 Git LFS 或外链）
