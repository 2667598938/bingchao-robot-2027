# 机器人代码入库说明

当前等待上传 ROSLander 全部相关代码。上传后按实际包名调整目录。

## 建议目录

```text
code/
├── ros2_ws/
│   └── src/
│       ├── roslender_bringup/        # 启动、底盘、传感器
│       ├── roslender_nav/            # SLAM、导航、航点
│       ├── roslender_vision/         # 深度相机、识别、标定
│       ├── roslender_manipulation/   # 6DOF 机械臂、抓取
│       └── bingchao_mission/         # 比赛任务状态机
├── scripts/                          # 测试、数据处理、标定脚本
├── config/                           # 参数、标定文件
├── launch/                           # 一键启动
└── tests/                            # 单元/集成测试
```

## 代码入库检查清单

- [ ] ROS 版本（Humble / Melodic / 其他）
- [ ] 主控型号（Jetson / 树莓派）
- [ ] 依赖列表（requirements.txt / rosdep）
- [ ] 一键启动命令
- [ ] 关键 topic / service / action 列表
- [ ] TF 树与坐标系约定
- [ ] 相机/机械臂标定文件
- [ ] 底盘参数（轮径、减速比、PID）
- [ ] 已知问题与注意事项
- [ ] 实机验证记录

## Git 约定

- `main`：可运行、可演示的稳定版本。
- `feature/<name>`：单个功能开发。
- `test/<name>`：低温/冰面测试分支。
- 提交信息用中文或英文均可，但要说清楚“改了什么、为什么”。

## 不要提交

- `build/`、`install/`、`log/`
- `.env`、SSH 私钥、Wi-Fi 密码、账号 token
- 含个人信息的报名表、身份证号、手机号
- 大体积 rosbag / 视频（用 Git LFS 或外链）

## 大文件

rosbag、视频、点云等大文件建议用 Git LFS：

```bash
git lfs install
git lfs track "*.bag" "*.mcap" "*.mp4"
```
