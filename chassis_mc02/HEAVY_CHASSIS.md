# Heavy MC02 底盘联调

## 构建

MC02 在本目录使用 GNU Make 和 Arm GNU Toolchain，默认生成 `build/heavy/Heavy_Chassis_MC02.elf`、`.hex` 和 `.bin`。Ozone 工程 `h723ozone.jdebug` 已指向该 ELF，按实际调试探头选择 J-Link。原框架演示用 `make HEAVY_CHASSIS=0` 单独构建。

```sh
make -C chassis_mc02 -j8
```

如果 WSL 有 Make、Arm GCC 装在 Windows，使用下面这条命令。在 Heavy 仓库根目录运行。

```powershell
wsl.exe -d Ubuntu-24.04 --cd /mnt/d/2027_Heavy/2027_Heavy --exec make -C chassis_mc02 -j8 CC=arm-none-eabi-gcc.exe 'AS=arm-none-eabi-gcc.exe -x assembler-with-cpp' CP=arm-none-eabi-objcopy.exe SZ=arm-none-eabi-size.exe
```

云台 C 板仍从仓库根目录用 CMake 独立编译。

```powershell
cmake -S . -B build/chassis-gimbal -G Ninja -DHEAVY_ARM_GIMBAL=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/chassis-gimbal --parallel 8
```

## 接线和操作

DR16 插云台 C 板 USART3。两板用 USART1 普通串口，交叉 TX/RX、共地，921600 8N1。命令和状态各按 10 ms 周期发送，切换命令类型时可提前发送。状态带 j0 输出轴实测角、原始状态字和两类电机反馈掩码。

| 拨杆 | 主轮 | j0 |
|---|---|---|
| 左中右上 | 零电流 | 左摇杆横向点动 |
| 左中右中 | 零电流 | 已使能时减速保持 |
| 左中右下 | 左纵前后、左横横移、右横转向 | 已使能时减速保持 |
| 双下 / DR16 掉线 | 零电流 | 请求失能 |

行走、j0、四个支撑轴独立判断各自的反馈和参数。进入行走档无需等待机械臂回零或支撑回位。任意有效的非双下档都允许已标定且配置有效的支撑轴独立回到保存的角度。板间指令超时 60 ms 时，MC02 让 DM 失能并给 C620 零电流。云台板的本地遥控逻辑继续以 DR16 为准。

### 临时 CAN 表

实际总线和轮位待核对，参数集中在 `application/heavy/heavy_chassis.c`。两路均用 1 Mbit/s 经典 CAN。

| 总线 | 位置 | 控制 / 反馈 |
|---|---|---|
| FDCAN1 | C620 左前、右前、左后、右后、左小轮、右小轮 | C620 编号 1–6 |
| FDCAN2 | 左、右摇臂 DM4340 | 0x31/0x41、0x32/0x42 |
| FDCAN2 | 左、右伸缩腿 DM6248P | 0x30/0x40、0x34/0x44 |
| FDCAN2 | j0 DM4340 | 0x33/0x43 |

主轮执行麦轮混控和轮速 PI，速度和电流限幅是台架初值。两只小轮持续读反馈并给零电流。用 `heavy_chassis_debug` 看反馈与目标。所有 DM 的控制变量是轴端角与轴端力矩。

## 调试与标定

1. 先联调 j0。拨左中右上，观察 MC02 的 `heavy_chassis_debug.link_fresh`、`dm_fresh` 第 4 位和 `dm_rad[4]`。低速点动后，在 C 板查看 `heavy_chassis_link_debug.yaw_shaft_rad` 是否随实物变化。j0 当前使用 2 N·m 台架限幅，方向和实车限位须核对。
2. 架起底盘，在例如左上右中的档位下，依次写 `heavy_chassis_calibration.test_wheel` 为 1 到 4。每次只给指定轮 150 ms 的 +500 电流指令。判断各轮正电流转动是否对应车体前进，分别写 `wheel_sign[0..3]` 为 +1 或 -1。拨双下，写 `save=1` 保存。左中右下验证前后、横移和转向，核对麦轮滚子排列和方向。
3. 支撑机构由外部支撑承重。双下，让四个支撑 DM 都有有效反馈，人工摆到目标姿态后写 `save=2`。先确认伸缩腿所需行程在电机可区分的上电位置范围内，再按实车负载配置 `heavy_chassis_dm_limit_nm[0..3]`。它们默认是 0，支撑轴保持失能。可通过调试器试限幅，验证后在源码中填入初值，以便重启后自动回位。
4. 调试变量 `save=3` 可同时保存两项标定。`result=1` 为成功，-1 为参数或反馈无效，-2 为尚在运行，-3 为 Flash 写入失败或空间已满。标定存于 H723 Flash 扇区 7，地址 0x080E0000。下载时只擦除固件镜像占用的扇区。CAN 轮位重新分配后需重新标定。
