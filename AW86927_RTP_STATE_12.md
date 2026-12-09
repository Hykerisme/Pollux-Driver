# AW86927 RTP 状态 12 低优先级记录

- **优先级：低**
- **状态：待调查**
- **记录日期：2026-12-09**

## 现象

2026-12-09 在 Surface 目标板烧录诊断固件后，复位及芯片 ID 检查均正常：

```text
AW86927 reset P4 readback err=ESP_OK output=1 level=1
ID probe addr=0x5A err=ESP_OK IDH=0x92 IDL=0x70
```

随后自动触觉写入出现：

```text
RTP append rejected; GLB_STATE=12
Automatic haptic write failed: ESP_ERR_INVALID_STATE
```

## 手册核对

数据手册 `datasheet/C5156158_有刷直流电机驱动芯片_AW86927FCR_规格书_WJ216085.PDF`：

- 第 35 页说明 `GLB_STATE` 位于寄存器 `0x3F`，列出的状态为 `0`（STANDBY）、`6`（CONT）、`7`（RAM）、`8`（RTP）、`9`（TRIG）和 `11`（BRAKE）。其中没有定义 `12`。
- 第 18 页描述 RTP 流程：设置 RTP 模式、触发 GO、等待约 1 ms、检查状态为 `8` 后持续写 RTP FIFO；FIFO 播放完后回到 STANDBY。

手册没有给出 `GLB_STATE=12` 的含义，也没有针对该状态的明确排查或恢复方案。

## 当前结论与后续

复位输出和芯片 ID 均已确认正常，因此此记录关注 RTP 运行时状态，不再归因于地址探测或复位释放。暂不作为阻塞问题处理；后续若需要恢复自动触觉，再采集 RTP 启动前后 `0x3F`、`0x01`、`0x08`、`0x09` 的寄存器值与时序，并结合硬件/厂商资料调查状态 `12`。目前不据此修改状态映射或增加猜测性的恢复逻辑。
