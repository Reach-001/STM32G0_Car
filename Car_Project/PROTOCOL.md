# STM32G071 ↔ ESP32-S3 串口通信协议（USART3）

- **物理层**：STM32 `USART3`（`PB10` TX / `PB11` RX，3.3 V TTL）↔ ESP32-S3 `P2` `UART0`（`GPIO43` TXD0 / `GPIO44` RXD0，交叉互联），GND 共地。
- **串口参数**：`115200` 波特率，8 数据位，无校验，1 停止位（`115200 8N1`）。
- **帧格式**：ASCII 文本行，以 `\r\n` 或 `\n` 结束；同时兼容无换行的单字节旧遥控指令 `F/B/L/R/S`（需 5 ms 帧尾静默确认，天然免疫 ESP32 上电 Boot 日志误触发）。

---

## 一、下行指令（ESP32-S3 / 网页上位机 → STM32）

### 1. 遥控指令（直连兼容 `reach_car_ble_ui`）
| 指令 | 示例 | 说明 |
| --- | --- | --- |
| `<speed>,<angle>\r\n` | `60,-15\r\n` | 匹配 `reach_car_ble_ui` `CSV v1`：`speed∈[-100,100]`，`angle∈[-45,45]`（负左转、正右转）；自动切入 `REMOTE`；`0,0` 触发 300 ms 电子刹车后转自由滑行 |
| `F` / `B` / `L` / `R` / `S` | `F` 或 `S\r\n` | 匹配 `reach_car_ble_ui` `legacy` 模式；`S` 立即刹停并锁定，需 `ARM` 解除 |

### 2. 模式与外设控制
| 指令 | 回复 | 说明 |
| --- | --- | --- |
| `PING\r\n` | `PONG\r\n` | 链路心跳探测 |
| `MODE,<0\|1\|2>\r\n` | `OK,MODE,<m>\r\n` | `0`=待机滑行，`1`=遥控，`2`=自动巡线（自动开启红外 MOS） |
| `MOS,<0\|1>\r\n` | `OK,MOS,<0\|1>\r\n` | 手动开关 `PB12` 循迹红外（待机下方便校准与对比环境光） |

### 3. 循迹校准与控制参数（供 ESP32-S3 2.8 寸屏实时调参）
| 指令 | 回复 | 说明 |
| --- | --- | --- |
| `TRK,TH,<0..255>\r\n` | `OK,TRK\r\n` | 设置 8 路循迹黑白阈值 |
| `TRK,POL,<0\|1>\r\n` | `OK,TRK\r\n` | 设置黑线极性：`0`=黑线值低（默认，适配 DP-IRP8307），`1`=黑线值高 |
| `TRK,DIFF,<0\|1>\r\n` | `OK,TRK\r\n` | 扣环境底噪开关：`1`=开启（`max(0, lit - env_base[i])`），`0`=直采原值 |
| `TRK,LAPS,<0..99>\r\n` | `OK,TRK\r\n` | 设置巡线停止线目标圈数：`0`=不限圈（关闭停止线停车），`1..99`=过停止线（8 路全黑）满 N 圈后刹停，默认 `1` |
| `CAL,ENV\r\n` | `ENV,...` + `OK,CAL,ENV\r\n`（或 `ERR,CAL,ENV\r\n`） | 一键自动环境光校准：STM32 自动关灯 20 ms 后各路连采 16 次求均值 `env_base[0..7]`，再自动开灯实时扣除 |
| `CAL,WHITE\r\n` | `OK,CAL,W,<val>\r\n`（若黑底已采则紧跟 `OK,CAL,TH,<th>,<min>,<max>\r\n`） | 传感器放在白底上，连采 16 帧取中间 6 路均值记为白底参考值；黑白均采完自动定阈值 |
| `CAL,BLACK\r\n` | `OK,CAL,B,<val>\r\n`（若白底已采则紧跟 `OK,CAL,TH,<th>,<min>,<max>\r\n`） | 传感器放在黑底或黑线上，连采 16 帧取最暗 2 路均值记为黑底参考值；黑白均采完自动定阈值 |
| `CAL,CLEAR\r\n` | `ENV,0,...` + `OK,CAL,CLR\r\n` | 将 8 路环境底噪 `env_base[0..7]` 清零 |
| `SRV,US,<500..2500>\r\n` | `SRV,...` | 直接输出舵机脉宽（µs，`PB1/TIM14_CH1`），用于机械对位微调 |
| `SRV,ANG,<-100..100>\r\n` | `SRV,...` | 按左右限位比例转动（`-100`=左限位，`0`=中位，`+100`=右限位，严格限幅防顶死） |
| `SRV,CAL,<L\|C\|R>\r\n` | `SRV,...` + `OK,SRV,CAL,<L\|C\|R>\r\n` | 将当前舵机脉宽记录为左限位(`L`) / 中位(`C`) / 右限位(`R`)，自动适配正反装 |
| `SRV,OFF\r\n` | `OK,SRV,OFF\r\n` | 停止舵机 PWM 输出（卸载） |
| `SPD,TRK,<mms>\r\n` | `OK,SPD\r\n` | 设置巡线基准速度（0..1100 mm/s） |
| `SPD,REM,<mms>\r\n` | `OK,SPD\r\n` | 设置遥控最大线速度（100..1100 mm/s） |
| `SPD,TRN,<mms>\r\n` | `OK,SPD\r\n` | 设置遥控最大转向差速（100..1100 mm/s） |
| `PID,V,<kp>,<ki>,<kd>\r\n` | `OK,PID\r\n` | 同时设置左右轮速度闭环 PID |
| `PID,L,<kp>,<ki>,<kd>\r\n` | `OK,PID\r\n` | 单独设置左轮速度闭环 PID |
| `PID,R,<kp>,<ki>,<kd>\r\n` | `OK,PID\r\n` | 单独设置右轮速度闭环 PID |
| `PID,S,<kp>,<ki>,<kd>\r\n` | `OK,PID\r\n` | 设置巡线转向外环 PID |
| `TEL,<ms>\r\n` | `OK,TEL,<ms>\r\n` | 设置自动遥测周期：`0`=关闭，`20..2000` ms（默认 `100` ms） |

### 4. 查询与 Flash 掉电保存
| 指令 | 回复 | 说明 |
| --- | --- | --- |
| `GET,STAT\r\n` | `STAT,...` | 立即返回一帧整车状态与电池电量 |
| `GET,TRK\r\n` | `TRK,...` | 立即返回一帧 8 路循迹值 |
| `GET,ENV\r\n` | `ENV,...` | 立即返回当前 8 路环境底噪均值 `env_base[0..7]` |
| `GET,SRV\r\n` | `SRV,...` | 立即返回当前舵机脉宽、角度与左/中/右三点校准值 |
| `GET,PARAM\r\n` | `PARAM,...` + `ENV,...` | 同步全部速度、PID、循迹、环境底噪与遥测参数（ESP32 上电/进入设置页时调用） |
| `SAVE\r\n` | `OK,SAVE\r\n` | 仅待机停稳后写入内部 Flash Page 63（含 `env_base[0..7]` 与 `track_threshold`，掉电不丢失） |
| `RESET,PARAM\r\n` | `OK,RESET\r\n` + `PARAM,...` | 恢复控制参数、保留红外及舵机校准并同步回 ESP32（如需掉电生效再发 `SAVE`） |

---

## 二、上行遥测与数据帧（STM32 → ESP32-S3）

### 1. 整车状态帧（`STAT`）
```text
STAT,<mode>,<bat_mv>,<bat_pct>,<bat_low>,<vl_mms>,<vr_mms>,<tl_mms>,<tr_mms>,<err>,<mos>,<lost>\r\n
```
- `mode`：`0`=IDLE，`1`=REMOTE，`2`=TRACK，`3`=BRAKING
- `bat_mv`：电池电压（mV，3S 分压 `68k/15k`）
- `bat_pct`：电池电量百分比（`0..100`，供屏幕右上角小电池图标渲染）
- `bat_low`：低压滞回告警（`1`=<10.5 V，`0`=>10.8 V）
- `vl_mms`, `vr_mms`：左右轮实测线速度（mm/s）
- `tl_mms`, `tr_mms`：左右轮目标线速度（mm/s）
- `err`：循迹加权偏差（`-100..+100`）
- `mos`：红外发射管当前激活状态（`0/1`）
- `lost`：是否全白丢线（`0/1`）

### 2. 8 路循迹帧（`TRK`）
```text
TRK,<r0>,<r1>,<r2>,<r3>,<r4>,<r5>,<r6>,<r7>,<mask_hex>,<err>,<th>,<pol>,<diff>\r\n
```
- `r0..r7`：8 路有效采样值（`0..255`，差分模式下为 `lit - ambient`）
- `mask_hex`：2 位十六进制位掩码（`bit0=CH0 .. bit7=CH7`，`1` 表示黑线）
- `err`：加权偏差（`-100..+100`）
- `th`, `pol`, `diff`：当前阈值、极性与差分模式状态

### 3. 8 路环境底噪帧（`ENV`）
```text
ENV,<e0>,<e1>,<e2>,<e3>,<e4>,<e5>,<e6>,<e7>\r\n
```
- `e0..e7`：每路在自动关灯期间采集 16 次求均值得到的环境光底噪（`0..255`），可随 `SAVE` 持久化到 Flash。

### 4. 舵机状态与校准帧（`SRV`）
```text
SRV,<cur_us>,<angle_deg>,<left_us>,<center_us>,<right_us>\r\n
```
- `cur_us`：当前输出脉宽（`500..2500` µs）
- `angle_deg`：按当前三点校准换算出的逻辑角度（`-90°` 左，`0°` 中，`+90°` 右）
- `left_us`, `center_us`, `right_us`：已标定的左 90° / 中位 0° / 右 90° 脉宽（支持 `SAVE` 掉电保存）

### 5. 参数同步帧（`PARAM`）
```text
PARAM,SPD,<trk_mms>,<rem_mms>,<turn_mms>\r\n
PARAM,PID,L,<kp>,<ki>,<kd>\r\n
PARAM,PID,R,<kp>,<ki>,<kd>\r\n
PARAM,PID,S,<kp>,<ki>,<kd>\r\n
ENV,<e0>,<e1>,<e2>,<e3>,<e4>,<e5>,<e6>,<e7>\r\n
PARAM,TRK,<th>,<pol>,<diff>,<manual_mos>,<tel_ms>,<laps>\r\n
```


## 操作保护与兼容性更新

本版需要同时更新 STM32 固件、ESP32 固件及内置网页。原有 `STAT` 字段保持不变；旧客户端仍能收取遥测，但急停后需要发送 `ARM` 才能再次行驶。

- `S`：锁定急停，刹车后释放；旧的 CSV 或 `F/B/L/R` 无法解除锁定。
- `ARM`：仅在待机、实测双轮速度绝对值小于 25 mm/s 且没有红外采样任务时解除急停。回复 `OK,ARM`，车辆保持停止。
- `0,0` / `MODE,0`：普通停车，不产生急停锁定。
- 遥控非零速度超过 1000 ms 没有新的遥控帧：停车并锁定。`PING` 与旧版 `HB` 不再延长运动有效期，ESP32 不再代发运动保活。
- `CAL`、`SRV`、`SAVE`、`RESET,PARAM` 必须在待机停稳且没有校准采样时执行，否则回复 `ERR,STOP_FIRST`。
- 校准采样期间拒绝新行驶指令及重复校准。舵机三点记录要求左右限位分居中位两侧，且各侧至少相差 50 us；无效记录回复 `ERR,SRV,CAL`。
- `RESET,PARAM` 现仅恢复控制参数，保留舵机三点限位、红外环境值、阈值、极性及环境扣除配置；恢复后仍需 `SAVE` 才会断电保留。
- `ERR,LOCKED`：需先解除急停；`ERR,BUSY`：等待刹车或采样结束。

每次 `GET,STAT` 和周期遥测在 `STAT` 后追加：

```text
SAFE,<locked>,<cal_state>,<stop_reason>,<lap_done>,<lap_target>,<run_ms>,<last_lap_ms>\r\n
```

`locked` 为 0/1；`cal_state` 为 0=空闲、1=环境光、2=白底、3=黑底采样。
`stop_reason` 为 0=无、1=主动停止、2=急停、3=遥控输入超时、4=连续丢线、5=循迹传感器异常、6=到达停止线（完成圈数）。该原因保留到下次启动，便于排障；解除锁定本身不启动。
`lap_done` 为本次巡线已完成圈数，`lap_target` 为当前目标圈数（`0` 表示不限圈），`run_ms` 为本次巡线实时/总用时（ms），`last_lap_ms` 为最近完成一圈用时（ms）。

KEY3 产生锁定急停；锁定后第一次短按 KEY1 只解除锁定，第二次短按才启动巡线。

自动巡线仍允许无线客户端断开后继续运行。多客户端控制权仲裁尚未加入，本版调试请使用一个控制端。
