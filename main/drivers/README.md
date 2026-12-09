# IMU 驱动配置

设备型号通过 ESP-IDF 的 `menuconfig` 在编译时选择。进入项目目录后运行：

```powershell
idf.py menuconfig
```

在配置菜单中打开 **Pollux Driver Configuration → Onboard IMU model**，选择板载型号，保存并退出后重新构建：

```powershell
idf.py build
```

首次配置默认选择 **LSM6DSV16XTR**，与当前硬件配置一致。若切换了板卡型号，请重新选择并构建；设置保存在项目的 `sdkconfig` 中。

两种型号使用独立配置头文件：

- `lsm6dsv16xtr.hpp`：WHO_AM_I 为 `0x70`，±4 g、±500 dps。
- `lsm6ds3tr_c.hpp`：WHO_AM_I 为 `0x6A`，±2 g、±250 dps。

启动时驱动会校验所选型号的 WHO_AM_I；型号不匹配时不会写入初始化寄存器，应用继续以无 IMU 模式运行。两种配置共用 I²C0、地址 `0x6A`、SDA GPIO47 和 SCL GPIO48。

## AW86927FCR

应用使用 `aw86927.hpp` / `aw86927.cpp` 作为 RTP 触觉驱动，并先通过 `pi4ioe5v6408.hpp` / `.cpp` 将扩展器 P4 拉高以释放 AW86927 的 RSTN。当前原理图中 R2 为 NC，因此 RSTN 上电时不能假设为高电平。PI4IOE5V6408 的 ADDR 上拉，I²C 地址为 `0x44`；AW86927 的 AD 选择 `0x5A` 或 `0x5B`，应用按芯片 ID 探测。

`Aw86927::init()` 将升压输出设为约 6.06 V，并启用 4.2 V 硬件 VBAT 补偿；完整 RTP 样本的目标幅度约为 4.2 V。更改该参考值或升压设置前，需确认 LRA 和供电规格。

Marble 调试固件通过 USB Serial/JTAG 控制台发送 `vibr:<HEX字节对>` 手动播放，例如 `vibr:007F8100`。每两个字符解析一个二补码样本：`00`=0、`7F`=+127、`81`=−127；`80`也限为−127，任一半字节非 HEX 时该样本按0处理。空、奇数个 HEX 字符或超过4096字节的波形会被拒绝。采样率固定12kHz，播放接口返回表示样本已写入FIFO，不表示播放完成。当前驱动使用芯片复位后的旁路供电，不启用VBAT补偿或升压。调试模式下自动钢珠滚动/碰撞触觉已关闭，钢珠物理和撞击声音继续运行。

Diodes PI4IOE5V6408 数据手册位于 `datasheet/PI4IOE5V6408_Datasheet.pdf`，AW86927FCR 数据手册也保存在 `datasheet/`。
