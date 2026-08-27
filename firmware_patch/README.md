# 固件补丁：屏蔽已拆掉的总线舵机

针对 RoArm-M3 官方开源固件 `RoArm-M3_example_20260701`。

> **代码来源与归属**
>
> 本目录下的 `RoArm-M3_config.h` 和 `RoArm-M3_module.h` 是 **Waveshare（微雪电子）**
> 的固件源码，来自其 wiki 下载区的 `RoArm-M3_example_20260701.zip`，
> 在此基础上打了本仓库的补丁。原始代码的著作权归 Waveshare 所有。
>
> 原包中未附带 LICENSE 文件，源码也没有版权声明，wiki 上称其为"开源程序"。
> 授权条款不明确，转分发和商用前请自行向 Waveshare 确认。
>
> 只想看改动本身的话，`skip-absent-servos.diff` 里就是全部（6 处，约 60 行），
> 那部分是本仓库的原创内容。原版源码可从
> <https://www.waveshare.net/wiki/RoArm-M3> 下载区自取。

从总线上拆掉舵机（比如为了减轻末端负载拆掉 roll 和夹爪）之后，固件的反馈率会
从十几赫兹掉到 **4Hz 左右**，闭环控制基本没法用。这个补丁把不在机上的 ID 从
总线轮询里去掉，恢复原有吞吐。

## 问题出在哪

调用链（行号对应 20260701 版）：

```
RoArm-M3_example.ino:202   loop() 每一轮都调 RoArmM3_getPosByServoFeedback()
        ↓
RoArm-M3_module.h:625      连续 getFeedback() 六个 ID：11,12,14,15,16,17
        ↓
RoArm-M3_module.h:73       getFeedback() -> st.FeedBack(servoID)
        ↓
SCServo 库                 读不到就一直等到 IOTimeOut（默认 100ms）才返回 -1
```

关键在于 `RoArmM3_getPosByServoFeedback()` 是在 `loop()` 里**无条件、不限速**调用的，
而处理串口指令的 `jsonCmdReceiveHandler()` 排在同一轮的后面。于是：

- 每缺一个舵机，每轮循环白等约 100ms
- 拆掉 roll(16) 和夹爪(17) 两个 → 每轮 +200ms
- 主循环频率掉到 ~4Hz，反馈和指令处理一起被拖垮
- 上位机以 10Hz 以上下发 T:1041 时，指令在 UART 缓冲里越堆越多，
  表现为"机械臂愣住两秒再猛地跟上"

实测数据（本机 RoArm-M3 Pro，拆掉 roll + 夹爪）：

| | 拆之前 | 拆之后 |
|---|---|---|
| T:105 往返 | 几十 ms | **193~230 ms** |
| 可用反馈率 | 12.5 Hz 稳定 | **4.3 Hz** |
| 可用控制频率 | 25 Hz | 8~10 Hz |

### 还有个更要命的：会把整条手臂弄塌

`waitMove2Goal()`（module.h:183）在等舵机到位时，一旦发现该 ID 读不到就会：

```c
if (!servoFeedback[InputID - 11].status) {
  servoTorqueCtrl1(254, 0);     // 广播 ID 254 = 松掉所有舵机的扭矩
  break;
}
```

而 `servoTorqueCtrl(254, 0)`（也就是 **T:210 松扭矩**）会先调 `Move_to_location()`，
那里面正好有一句 `waitMove2Goal(ROLL_SERVO_ID, ...)`。

所以在缺 roll 舵机的机器上，**每次发"松扭矩"，固件会先驱动手臂去初始位姿，
半路发现 roll 读不到，就广播松掉全部扭矩 —— 手臂在运动中直接塌下来**。

顺带一提，即使舵机齐全，`{"T":210,"cmd":0}` 也会先把手臂开到初始位姿再松开，
不是"原地松手"。想手动摆姿势的话要注意这一点。

### 固件已经把线索报出来了

读不到的 ID，反馈里的扭矩位是 0。

```
"torswitchR":0,"torswitchG":0     ← roll 和夹爪读不到
"torswitchB":1,"torswitchS":1,"torswitchE":1,"torswitchT":1
```

`py diagnose.py COM5` 会直接把这个指纹和实测吞吐一起报出来。

## 改了什么

只动两个文件、三处，全部由 `#define` 开关控制，不影响完整装配的机器。

**`RoArm-M3_config.h`** —— 在舵机 ID 定义后面加开关：

```c
#define SERVO_ABSENT_WRIST    0   // ID 15
#define SERVO_ABSENT_ROLL     1   // ID 16 已拆
#define SERVO_ABSENT_GRIPPER  1   // ID 17 已拆
```

**`RoArm-M3_module.h`** ——

1. 加 `servoIsAbsent()` 判断函数
2. `getFeedback()` 开头短路：不在机的 ID 直接填固定值返回，完全不碰总线
3. `waitMove2Goal()` 开头直接返回：不在机的 ID 永远等不到到位，
   进了那个循环就会触发广播松扭矩
4. `RoArmM3_getPosByServoFeedback()` 里用 `#if` 跳过对应的轮询
5. `Move_to_location()` 和初始化流程里，不给不在机的舵机发位置指令

填的固定值是有讲究的：

- `pos = ARM_SERVO_MIDDLE_POS`(2047)：`calculateRadByFeedback()` 拿它算角度时，
  ROLL 得 0、夹爪得 3.14 —— 正好是这两个关节的常态值，上位机看到的 `r`/`g`
  仍是合理数字而不是垃圾，逆解也不会被带偏
- `current = 0`：**必须**，否则 `Stall_detection()`（module.h:943）会用它和
  `Protective_current` 比较，误报过流
- `Torquestatus = 0`：保持"读不到"的语义，诊断工具那条指纹还能用

## 怎么用

1. 从 wiki 下载区拿到 `RoArm-M3_example_20260701.zip` 并解压
2. 把补丁打上，二选一：
   - `git apply skip-absent-servos.diff`（在解压出来的目录上层执行）
   - 或直接用本目录下改好的 `RoArm-M3_config.h`、`RoArm-M3_module.h` 覆盖同名文件
3. 按你实际拆了哪些舵机改 `SERVO_ABSENT_*` 开关（全 0 就是原版行为）
4. Arduino IDE 打开 `RoArm-M3_example.ino`，开发板选 **ESP32 Dev Module**，
   装好依赖库（`SCServo`、`ArduinoJson`、`INA219_WE`、`LittleFS` 等，
   wiki 下载区有"Arduino 依赖库整理工具"），编译上传

**烧录前建议先把当前固件备份**：解压包里已经带了编译产物
`build/esp32.esp32.esp32/RoArm-M3_example.ino.merged.bin`，
万一刷坏了可以用 wiki 的 `RoArm-M3_FACTORY` 工具恢复出厂。

## 怎么验证有没有效

```bash
py diagnose.py COM5
```

看最后一步的吞吐。预期从 4.3 Hz 回到 **10 Hz 以上**（步骤 6 会直接给结论）。
然后把 `reach_cli.py` 的 `--rate` 调回 20~25，闭环带宽就回来了。

## 别的办法

如果不想动固件：**把舵机从臂上卸下来，但用延长线仍接在总线上**（让它们躺桌面上）。
末端负载照样减掉了，总线是健康的，零风险。

## 实测结果（已烧录验证）

在 RoArm-M3 Pro（拆掉 roll + 夹爪）上编译烧录后：

| | 补丁前 | 补丁后 |
|---|---|---|
| 反馈吞吐 | 4.3 Hz | **23.1 Hz** |
| 可用控制频率 | 4~6 Hz | 25 Hz |
| 水平前伸可用行程 | 68 mm（闭环追不上就被判据掐了） | **249 mm** |
| 直线度 最大 \|dz\| | 27 mm | **5.3~7.3 mm** |

编译产物 1,254,192 字节，占 huge_app 分区的 39%。

### 编译环境（实测可用的组合）

- arduino-cli 1.5.2 + `esp32:esp32@3.0.7`
- FQBN：`esp32:esp32:esp32:PartitionScheme=huge_app,PSRAM=enabled`
- 依赖库：ArduinoJson 7.4.3、SCServo 1.0.2、**INA219_WE 1.3.8**、
  Adafruit SSD1306 2.5.17（含 GFX / BusIO）、ESPAsyncWebServer 3.1.0、AsyncTCP 1.1.4

两个坑：

1. **INA219_WE 必须用 1.3.x**。1.4.x 把 `BIT_MODE_9` / `PG_320` / `BRNG_16`
   这几个常量改名了，固件编不过。
2. **ESPAsyncWebServer 3.1.0 要改一行**。它用的
   `mbedtls_md5_starts_ret` / `_update_ret` / `_finish_ret` 在 ESP32 core 3.x
   带的 mbedtls 里已经删掉了。把 `src/WebAuthentication.cpp` 里那三处的
   `_ret` 后缀去掉即可（是纯别名，行为一致）。
   不要换成维护中的分支——那些分支删掉了固件在用的 `send_P`。

### 备份与恢复

烧录前已把整片 4MB flash 备份到 `backup/roarm-m3-stock-*.bin`。要整盘还原：

```bash
py -m esptool --port COM5 write-flash 0 backup/roarm-m3-stock-20260827-1002.bin
```

## 注意

- 补丁已在真机上编译烧录并验证（数据见上一节）。开关全填 0 重编能还原原版行为，
  两个版本的二进制差 96 字节，说明 `#if` 确实在起作用。
- 如果之后把舵机装回去了，记得把对应的 `SERVO_ABSENT_*` 改回 0 并重新烧录，
  否则固件会一直忽略那个关节。
- `st.WritePosEx()` 那些写指令不等回复，所以缺失舵机在写入路径上不产生延迟，
  补丁没有动写入部分 —— 保持改动最小。
