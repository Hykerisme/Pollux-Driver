# Pollux 电子盆景 · ESP32-S3 屏幕渲染 Demo

把 `scenes/current_bonsai_v2.yaml`（Pollux Bonsai Studio 场景）直接编译成
**ESP32-S3-Touch-AMOLED-1.43C（466×466 圆屏）** 上的实时动画，场景变量全部
替换为真实硬件数据。

参考工程：`amoled-waveshare-1.43c`（QSPI 屏 / IMU 驱动）与
`amoled-waveshare-1.43c-audio`（同一硬件）。

## 当前 demo：流体高度场

当前 `main/main.cpp` 运行 32×32 整数高度场，绘制四层水面时按像素中心对高度做双线性插值，再依高度阈值生成连续的层轮廓，避免波纹沿模拟网格呈现方块。水面先绘制到 116×116 RGB565 画布，再使用整数分离插值放大至 466×466 的 DMA 条带；放大使用打包标量运算，并非 SIMD。水池以 45° 俯视投影为椭圆；晃动或快速倾斜机身时，波从 IMU 方向对应的池壁短弧向内传播，遇壁反射。晃动越强，起波弧越长；同一段外圈亮起一格厚的弧带，约半秒淡回原色。静置不自动起波，按 BOOT 可在左右侧交替触发。

板载 AW86927FCR 驱动 X 轴线性马达。应用通过 PI4IOE5V6408Z 的 P4 拉高 AW_RSTN（原理图 R2 为 NC），检测 AW86927 后使用 12 kHz I²C RTP 波形输出。若触觉芯片未检测到，LCD、IMU 与流体动画仍继续运行。X 向撞壁使用 180 + 280 Hz（混音前 PCM 振幅上限 28%），Y 向使用 180 + 190 Hz（35%）；各壁格的冲击按方向累加，以 12.5 ms 仿真步更新 X/Y 权重，不等取峰、不设固定强度门槛。连续载波保持相位，权重变化在 4 ms 内渐变；撞壁的包络由实时压力决定，不再固定脉冲、衰减和制动周期。推水仍用 `16 180 30 32 15 1`，左右同强度时整体反相 180°，纯 Y 起波仍较弱。

撞壁、推水和串口测试在同一条 12 kHz RTP 混音流中实时相加并限幅，每块 10 ms；混音结果转换为 AW86927 要求的 8-bit 二补码波形。最多同时混合 3 路推水与 2 路测试，外加 X/Y 撞壁。静音块不写入 RTP FIFO，马达在 FIFO 播完后停止。

不需要 BOOT 键：在 USB 串口终端（115200）发送 `haptic-test [振幅百分比 主频Hz 副频Hz 脉冲数 衰减周期 制动脉冲数]` 并回车，例如 `haptic-test 65 180 240 8 2 1`。频率为 0 时跳过对应分量；振幅范围 0–100%，频率范围 0–3000 Hz，单次波形不超过 4 秒。省略参数时使用 `65 180 0 8 2 0`。测试波形混入 RTP 流，不改变芯片输出增益设置。

盆景版源代码备份在 `backups/bonsai/`。其渲染器、场景和 IMU 文件仍保留在原位置；要切回盆景，恢复备份的 `main/main.cpp`，在现有 ESP-IDF 环境执行 `idf.py build` 即可。以下为盆景版说明。

## 运行效果

21 个图层（金色浮岛球体、海面、小船、星轨、云、涟漪……）在圆屏上逐帧
渲染。倾斜机身 → `${pitch}/${roll}` 改变视角；转动 → `${yaw}`；晃动 →
`${shake}` 触发小船摇摆与涟漪扩散；按 **BOOT** 键可手动注入一次摇晃。

## 变量替换（YAML → 真实变量）

| YAML 变量 | 固件来源 |
| --- | --- |
| `${time}` / `${time_s}` | `esp_timer` 开机毫秒 / 秒 |
| `${pitch}` `${roll}` | LSM6DS3TR-C 加速度计，与参考工程相同的 **3 点滑动平均**后由重力方向计算（`asin(ay)`、`asin(ax)`） |
| `${yaw}` | 加速度计无法观测偏航；用陀螺仪 Z 轴积分（±180°，缓慢回零抑制漂移） |
| `${ax}` `${ay}` `${az}` | 滤波后的单位重力分量（g，屏幕朝上时 az≈1） |
| `${gx}` `${gy}` `${gz}` | 低通滤波后的角速度（deg/s） |
| `${shake}` | 重力方向变化速度 + 角速度 + 加速度偏差得到的运动能量 0..2，`exp(-2.8·dt)` 衰减，BOOT 键 +1 |
| `${encoder}` | 板载无磁编码器：以 12°/s 虚拟旋钮旋转（可在 `render_task` 中替换为真实编码器） |
| `${base}` | 该属性在 YAML 里的 `init` 值，生成期直接折叠成常量 |

IMU 采样周期 16 ms（与参考工程 `imu_task` 一致），寄存器配置为 104 Hz / ±2 g / ±250 dps。
pitch/roll 采用 `asin` 反解（roll 范围 ±90°），避免 `atan2` 在 ±180° 附近环绕导致画面突然翻转。
由于场景 YAML 的 pitch 约定与实际机身方向相反，送表达式前做了符号反向映射并叠加 +35° 偏移
（`main/main.cpp` 的 `BONSAI_SCENE_PITCH_SIGN = -1.0f`、`BONSAI_SCENE_PITCH_OFFSET = 35.0f`，
场景修正后分别改回 `+1.0f` / `0.0f` 即可）。
如实际倾斜方向相反，调整 `main/bonsai_imu.cpp` 中 pitch/roll 的正负号即可。IMU 缺失时自动退化为
`az=1g` 静止姿态，动画仍由时间驱动。

## 表达式：构建期编译 + 查表 + 单精度 + 无除法

`tools/gen_scene.py` 在**构建期**解析 YAML 中的表达式，翻译成单精度 C++
代码写入 `main/bonsai_scene_data.h`（例如
`out[BS_PROP_X] = (233.0f) - v.roll * 0.25f`），由 GCC 做常量折叠；设备端不再
解析/解释表达式字符串。

- 三角函数：1024 项正弦查表 + 线性插值（`main/bonsai_sin_table.h`），
  弧度/角度两套包装（`bs::sin_r/sin_d/cos_r/cos_d`）。
- 除法：字面量除数在生成期折成乘法；变量除数用 `bs::divf`
  （位技巧倒数 + 两次 Newton 迭代），全程不调用软浮点除法器。
- `sqrt` 直接映射硬件 `sqrtf`；`hypot` 用 `sqrtf(a*a+b*b)`。
- 所有表达式中间结果均为单精度 `float`。

## 渲染：整数优先 + 条带双缓冲 + DMA

内部 SRAM 只有 512 KB，因此**不做整屏 RGB565 双缓冲**：

- **整数扫描线光栅化**（热路径）：图形边以 Q16.16 定点表示，每行 4 条子扫描线
  采样，水平覆盖累积成整数覆盖率（1/64 px），RGB565 alpha 混合为纯整数运算
  （`div255` 用乘法移位实现）。填充类椭圆使用 96 边多边形近似（最大径向误差
  ~0.1 px）。
- **SDF 回退**（小面积图形）：圆角矩形、胶囊线、圆弧、描边椭圆仍用单精度
  SDF（覆盖率→alpha 取整），逐像素除法已替换为 Newton 倒数。
- **条形双缓冲**：2 块 `466×40` RGB565 内部 DMA 缓冲（各 37,280 B），
  `MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL`。
- **按带渲染**：`BsRenderer::begin_frame()` 每帧烘焙一次几何，`draw_rows()`
  只光栅化指定行段，直接写入 DMA 条带；默认 `BONSAI_RENDER_DIV=2`（233 px
  宽渲染），随后在条带缓冲内**原地** 2× 放大。
- **字节序**：SH8601 按大端锁存 RGB565 像素，ESP32 内存为小端，因此在 2× 放大
  的同时完成 16 位字节交换（不额外增加一遍遍历），否则颜色会变成黄/橙/品红。
- **异步刷屏**：注册 `on_color_trans_done` 回调，用计数信号量（初值 2）管理两块
  条带；条带 N 由 DMA 传输时，CPU 渲染条带 N+1，严格交替复用，互不踩踏。
  可通过 `LCD_ASYNC_FLUSH` 切回同步模式用于排查。

默认编译配置为 **CPU 240 MHz + 体积优化（`-Os`，`CONFIG_COMPILER_OPTIMIZATION_SIZE`）**，
空闲姿态下约 20 fps（draw ≈ 36 ms / 放大+换序 ≈ 4.5 ms / 提交 ≈ 3.5 ms）。

调优开关（`main/main.cpp` / `main/bonsai_renderer.cpp`）：

| 宏 | 默认 | 说明 |
| --- | --- | --- |
| `BONSAI_RENDER_DIV` | 2 | 1 = 466 原生分辨率（更清晰、更慢）；2 = 233 + 2× 放大 |
| `BAND_ROWS` | 40 | 每条带输出行数（DMA 事务大小 = 466×40×2 B） |
| `FRAME_PERIOD_MS` | 33 | 目标帧间隔（实际受渲染耗时限制） |
| `LCD_ASYNC_FLUSH` | 1 | 1 = DMA 与渲染重叠；0 = 同步刷屏（排查用） |
| `kSubrows` | 4 | 每条扫描线的垂直采样数（边缘 AA 平滑度） |

## 构建 / 烧录

```powershell
. C:\Espressif\tools\Microsoft.v6.1.1.PowerShell_profile.ps1   # IDF v6.1.1
cd C:\Users\hi\Documents\Code\git_projects\Pollux-render-test
idf.py -DIDF_TARGET=esp32s3 build
idf.py -p COM11 flash monitor      # 按实际串口修改
```

> 若当前终端来自 Git Bash（设置了 `MSYSTEM`），请先在 PowerShell 中
> `Remove-Item Env:MSYSTEM`，IDF 6 不再支持 MSys 环境。

固件启动日志会输出 `render div`、内部/PSRAM 余量以及每 30 帧的
`fps / render 耗时 / 绘制像素数`。

## 修改 / 重新生成场景

1. 用 Bonsai Studio 编辑场景并导出 YAML（或直接改 `scenes/current_bonsai_v2.yaml`）。
2. 重新生成头文件与正弦表：

```powershell
C:\Espressif\tools\python\v6.1.1\venv\Scripts\python.exe tools\gen_scene.py ^
    scenes\current_bonsai_v2.yaml main\bonsai_scene_data.h main\bonsai_sin_table.h
```

3. `idf.py build`。

生成器支持 Studio 的全部表达式语法：`${base} ${time} ${pitch} …`、
`+ - * / % ^ !`、比较/逻辑/三元、`sin cos tan sind cosd tand asin acos atan
atan2 sqrt cbrt pow exp log ln log10 log2 hypot abs floor ceil round trunc
frac sign mod min max clamp lerp mix step smoothstep pingpong wave noise`,
常量 `pi tau e`。

## 主机验证（无需硬件）

`host_test/` 可用 MinGW g++ 在 PC 上渲染同一场景，并与官方 Studio 渲染器
逐像素对比：

```powershell
g++ -O2 -std=c++17 -I main host_test/test_render.cpp main/bonsai_renderer.cpp -o host_test/test_render.exe
./host_test/test_render.exe                      # 生成 frame_div1/div2.ppm，并校验按带渲染逐像素一致

# 官方 Studio 参考渲染（使用其实例实现的 SDF 渲染器）
python host_test/gen_studio_ref.py scenes/current_bonsai_v2.yaml host_test/studio_scene_gen.h
g++ -O2 -std=c++17 -I <bonsai_studio>/src -I host_test host_test/studio_ref.cpp ^
    <bonsai_studio>/src/bonsai_renderer.cpp <bonsai_studio>/src/expr_eval.cpp -o host_test/studio_ref.exe
./host_test/studio_ref.exe
python host_test/compare.py                      # 平均通道差 ~1.2/255，差异集中在边缘 AA
```

（PPM→PNG 用 `host_test/ppm_to_png.py`。）

## 已知限制与注意

- **轻微撕裂**：条形流式刷屏（渲染一带、传一带）在运动中会有轻微撕裂，这是该方案的折中；
  如需完全消除，可改为整屏 PSRAM 缓冲 + TE 垂直同步后在消隐期刷屏。
- **面板初始化需与参考 demo 保持一致**：SPI 总线的可选引脚保持零初始化（`quadwp/quadhd`
  等不要改成 `-1`），且 GPIO0（BOOT）不要在 `panel_init()` 之前配置。调试过程中这些变体
  曾导致面板全黑。
- `${yaw}` 依赖陀螺积分，长时间会有缓慢漂移；`${encoder}` 为虚拟旋钮（板载无磁编码器）。
- 表达式求值按 YAML 场景 466×466 画布坐标设计；如替换为其他场景，重新运行
  `tools/gen_scene.py` 即可。

## 目录

```
main/
  main.cpp               屏初始化、IMU 任务、按带渲染 + 异步 DMA 刷屏
  bonsai_renderer.*      整数扫描线渲染器 + 小面积 SDF 回退
  bonsai_imu.*           LSM6DS3TR-C → pitch/roll/yaw/shake 变量
  bonsai_math.h          单精度查表三角函数、Newton 倒数、夹取等
  bonsai_scene_data.h    由 YAML 生成的场景 + 编译期表达式（勿手改）
  bonsai_sin_table.h     生成的 1024 项正弦表（勿手改）
scenes/                  场景 YAML
tools/gen_scene.py       YAML → C++ 表达式/场景数据生成器
host_test/               PC 端渲染与参考对比工具
```
