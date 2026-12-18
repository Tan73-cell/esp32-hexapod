# ESP32-S3 六足机器人

用手机浏览器控制 18 个 MG90S 舵机。ESP32-S3 自建 Wi-Fi 热点，通过 WebSocket 接收双摇杆指令，由两块 PCA9685 驱动六条腿。支持全向移动、原地转向和边走边转。

[接线和标定](docs/hardware.md) · [步态和保护机制](docs/motion.md) · [手机控制页源码](main/index.html) · [离线测试](tests/run.py)

## 快速开始

本项目使用 ESP-IDF 6.1。默认硬件为 ESP32-S3、16 MB Flash、八线 PSRAM。更换模组时请先核对 [默认配置](sdkconfig.defaults) 和 [分区表](partitions-16MIB.csv)。

1. 按[接线表](docs/hardware.md)连接控制板和驱动板。首次测试请架空机身，预留六条腿的活动空间。
2. 在已加载 ESP-IDF 环境的终端中克隆项目并配置热点。

   ```sh
   git clone https://github.com/Tan73-cell/esp32-hexapod.git
   cd esp32-hexapod
   idf.py menuconfig
   ```

3. 在 **Hexapod Wi-Fi → SoftAP password** 中设置 8～63 字节的密码并保存。密码保存在本地 `sdkconfig`。默认遥控模式下，留空或长度无效会禁用热点和运动。请勿上传本地配置、构建日志或含密码的固件。
4. 编译并烧录。将示例中的 `COM5` 换成实际串口。

   ```sh
   idf.py build
   idf.py -p COM5 flash monitor
   ```

5. 手机连接 **HexapodRobot**，保持连接，即使系统提示没有互联网。打开 [http://192.168.4.1](http://192.168.4.1)。自检通过后点 **启用舵机并站立**，保持页面在前台。

## 操控

| 控件 | 操作 |
| --- | --- |
| 左摇杆 | 前进、后退、横移和斜走 |
| 右摇杆 | 原地旋转，或与左摇杆组合转弯 |
| 速度滑块 | 10%～100%，首次测试建议从 10% 开始 |
| 松开两个摇杆或点停止 | 平滑收步，保持站姿 |
| 急停关输出 | 尝试关闭两块驱动板的 PWM，锁定运动直到重启 |

**急停时机身可能下落。** 软件急停无法切断舵机电源。出现关节顶死、明显干涉或无法确认输出关闭时，请断开舵机供电后排查。

## 源码导航

| 位置 | 用途 |
| --- | --- |
| [main/main.c](main/main.c) | 启动流程与硬件测试开关 |
| [main/robot_wifi.c](main/robot_wifi.c) · [main/index.html](main/index.html) | 热点、WebSocket 与内嵌网页 |
| [main/robot_control.c](main/robot_control.c) | 运动状态、控制权、超时和故障保护 |
| [main/robot_gait.c](main/robot_gait.c) · [main/robot_kinematics.c](main/robot_kinematics.c) | 三角步态、足端轨迹和正逆运动学 |
| [main/robot_leg_motion.c](main/robot_leg_motion.c) · [main/robot_joint_calibration.c](main/robot_joint_calibration.c) | 姿态下发、通道映射、中位和角度限位 |
| [components/BSP](components/BSP) | I²C、PCA9685 和 LED 驱动 |
| [tests](tests) | 轨迹和保护逻辑的主机测试 |

## 离线测试

安装 Python 3 和支持 C11 的 GCC，在项目根目录运行以下命令。可用环境变量 `CC` 指定其他兼容编译器。

```sh
python tests/run.py
```

测试使用模拟驱动板，覆盖行走轨迹、方向、限位、控制权、超时、急停和通信故障。实际装配方向、落脚稳定性和电源负载需在实机上验证。
