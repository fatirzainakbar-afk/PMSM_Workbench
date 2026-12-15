# 零依赖纯 C99 最小固件接入示例 (`minimal_c_slave`)

本目录展示**任意第三方电机固件**（STM32 HAL、GD32、CH32、TI C2000、ESP32 或裸机 C/RTOS，完全不依赖任何外部库）如何在 15 分钟内接入 **PMSM Workbench**。

## 文件说明

| 文件 | 用途 |
| --- | --- |
| [`pmsm_wb_slave.h`](pmsm_wb_slave.h) / [`pmsm_wb_slave.c`](pmsm_wb_slave.c) | 直接复制到你的工程即可使用的零依赖纯 C99 协议栈（Modbus RTU + `0xFE00` 握手 + 域 0/1 + 业务区回调 + DATA/LOG 身份应答 + JustFloat 封包） |
| [`demo_od_schema.h`](demo_od_schema.h) | 由 `pmsm_cli.py od-check` 基于 [`../../profiles/DEMO_od_profile.json`](../../profiles/DEMO_od_profile.json) 自动生成的 `APP_OD_SCHEMA_HASH` 契约指纹头文件 |
| [`test_minimal_slave.c`](test_minimal_slave.c) | 完整可编译运行的示例固件主程序与宿主端自测 |

---

## 15 分钟移植 4 步走

1. **复制文件**：将 `pmsm_wb_slave.h` 与 `pmsm_wb_slave.c` 加入你的 MCU 工程。
2. **编写你板子的业务字典 JSON 并生成指纹**：
   - 复制 [`../../profiles/DEMO_od_profile.json`](../../profiles/DEMO_od_profile.json)，修改 `board_tag`（4 位 ASCII，如 `"MYBD"`）与 `objects` 参数表；
   - 运行校验与指纹生成命令（若原型期暂不做指纹强校验，固件里 `OdSchemaHash` 填 `0` 也可跳过此步）：
     ```bash
     python app/pmsm_cli.py od-check my_od_profile.json --emit-schema my_od_schema.h
     ```
3. **初始化并绑定串口收发**：
   - 上电调用 `PMSM_WB_Init(&g_Slave, &sys_info, &ops, &g_MyParams)`；
   - 在你的 CMD 串口空闲中断 / 帧超时（3.5 字符静默，115200 bps 约 1.75 ms）收到完整 Modbus RTU 帧后调用：
     ```c
     size_t tx_len = PMSM_WB_HandleModbusFrame(&g_Slave, rx_buf, rx_len, tx_buf, sizeof(tx_buf));
     if (tx_len > 0U)
     {
         MyUart_Send(tx_buf, tx_len); /* 若为 RS-485，发送前后切换 DE 引脚即可 */
     }
     ```
   - 在控制周期刷新 `g_Slave.Telem` 字段，在状态机中消费 `g_Slave.Ctrl` 字段（`RunCmd` / `CtrlMode` / `SpdTarget_q16` 等）。
4. **（可选）接入高速示波器 DATA 口与 LOG 口**：
   - DATA 口收到字节时喂给 `PMSM_WB_FeedIdProbeByte()`，返回 `true` 时回发 `PMSM_WB_BuildDataIdFrame()` 产生的 32 B 帧；
   - 当 `g_Slave.Ctrl.TelemGroup != 0` 时，按节拍调用 `PMSM_WB_BuildJustFloatFrame(ch0, ch1, ch2, ch3, jf_buf)` 发往 DATA 口，即可在上位机解锁实时示波器、双光标与 FFT；
   - LOG 口识别到 `?PMSM:ID\n` 时输出 `PMSM_WB_BuildLogIdLine()` 生成的单行文本。

---

## 本机一键编译与交叉验证

```bash
cc -std=c99 -Wall -Wextra -Werror pmsm_wb_slave.c test_minimal_slave.c -o /tmp/test_minimal_slave
/tmp/test_minimal_slave
```

完整协议位定义与帧格式见 [`../protocol_spec.md`](../protocol_spec.md)。
