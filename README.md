# STM32G071 + ESP32-S3 阿克曼智能循迹小车

基于 **STM32G071CBU6** 主控与 **ESP32-S3 2.8 寸 IPS 电容触摸屏（ES3C28P / ES3N28P）** 的阿克曼转向智能小车完整工程，支持 **8 路自动消环境光红外循迹**、**前轮舵机三点限位校准**、**后双轮独立速度闭环 + 阿克曼电子差速**、**板载中文触控调参** 以及 **BLE 蓝牙上位机遥控（兼容 `reach_car_ble_ui`）**。

---

## 目录结构

```text
STM32G0_Car/
├── Board_Test/       # 原厂/基础硬件逐项自检工程（电机、编码器、ADC、超声波、I2C/SPI/UART、MOS）
├── Car_Project/      # STM32G071CBU6 正式非阻塞小车控制固件（BSP + APP + Flash 掉电参数）
│   ├── User/config/  # board_config.h 集中硬件与控制参数配置
│   ├── User/bsp/     # 电机、舵机、编码器、ADS7830(软件I2C)、8路循迹、电池、串口、Flash
│   ├── User/app/     # 阿克曼运动学与PID控制、整车状态机、串口协议、1ms调度器
│   └── PROTOCOL.md   # STM32 <-> ESP32-S3 串口 ASCII 双向通信协议文档
├── ESP32_UI/         # ESP32-S3 2.8" 320x240 LVGL 9 中文触控界面 + NimBLE 蓝牙桥接固件
│   ├── main/         # 显示/触摸驱动、5页清新薄荷绿UI、4bpp中文字库、UART0/BLE双核桥接
│   └── README.md     # ESP32-S3 硬件引脚、LVGL 依赖拉取与编译烧录说明
├── reach_car_ble_ui/ # Web Bluetooth 蓝牙遥控上位机网页（直连 Reach_Car FFF0/FFF1/FFF2）
│   ├── index.html    # 单文件清新薄荷绿遥控与串口日志界面（支持 CSV v1 与 Legacy 模式）
│   └── README.md     # 上位机使用说明
└── README.md         # 本说明文档
```

---

## 硬件配置总览

### 1. STM32G071CBU6 主控（64 MHz / 128 KB Flash / 36 KB RAM）

| 模块 | 芯片 / 器件 | 引脚与外设 | 关键参数 |
| --- | --- | --- | --- |
| 后轮电机驱动 | 2× `CP2119LDTR` (+7.5V) | `TIM1 CH1~4` (`PA8/PA9` 左, `PA10/PA11` 右) | 20 kHz 慢衰减（电子刹车调速），`ARR=3199` |
| 后轮编码器 | 2× `MD310Z20_7.4V` | `TIM2` (`PA15/PB3` 左), `TIM3` (`PB4/PB5` 右) | 13 线 × 4 倍频 × 1:20 = `1040` 脉冲/圈，轮径 `54 mm` |
| 前轮转向舵机 | 50 Hz 舵机 | `TIM14 CH1` (`PB1`) | 1 µs 分辨率，20 ms 周期，限幅 `500..2500 us` |
| 8 路红外循迹 | `ADS7830IPWR` + `DP-IRP8307` | `PB9`(SCL) / `PB8`(SDA), `PB12`(SI2302A NMOS) | `0x4B`，白高黑低；主板 U14 与循迹板 U3 线序交叉，已在软件中自动对调（`ADS7830_SWAP_SCL_SDA=1`） |
| 电池电压监测 | 3S 锂电池 (`68k/15k` 分压) | `ADC1_IN10` (`PB2`) | 8 点滑动滤波 + 3S LiPo 电量查表，`<10.5V` 低压告警、`>10.8V` 解除 |
| 屏控通信串口 | TTL 3.3V | `USART3` (`PB10` TX / `PB11` RX) | `115200 8N1`，中断环形缓冲区，无阻塞 |
| 按键与指示灯 | KEY1~3 / LED1~2 | `PD1~PD3` / `PA0~PA1` | 30 ms 消抖；KEY1 启停巡线，KEY2 红外切换，KEY3 急停 |
| 参数掉电保存 | 内部 Flash Page 63 | `0x0801F800` (2 KB) | 64 位双字写入 + CRC32 校验，保存 PID/速度/红外底噪/阈值/舵机限位 |

### 2. ESP32-S3 2.8 寸触控屏（ES3C28P / ES3N28P）

| 外设 | 芯片 / 接口 | 引脚 | 说明 |
| --- | --- | --- | --- |
| 显示屏 | `ILI9341V` 2.8" IPS (320×240 横屏) | SPI2 40 MHz DMA + `GPIO45` 背光 PWM | 双行缓冲内部 SRAM，Core 1 独占 60 FPS 渲染 |
| 电容触摸 | `FT6336G` (I2C) | `SDA=16, SCL=15, INT=17, RST=18` | 已按实测有效量程 `raw_x ∈ [0..220]` 线性校准 |
| STM32 通信 | `P2` 排针 `UART0` | `TX=GPIO43, RX=GPIO44` | 交叉连接 STM32 `PB11/PB10`，USB 仅作下载/日志口 |
| 无线通信 | Wi-Fi SoftAP + NimBLE 双模共存 | 热点 `Reach_Car` (密码 `12345678`) / BLE `FFF0/FFF1/FFF2` | 手机/iPad/电脑连热点访问 `http://192.168.4.1` 走 WebSocket；电脑 Chrome 也可直连 BLE |

---

## 控制算法与核心特性

### 1. 阿克曼运动学与后轮电子差速
- 几何参数：轴距 $L = 125.0\text{ mm}$，后轮距 $W = 125.6\text{ mm}$，左右限位最大物理转角 $\delta_{\max} = 40^\circ$。
- 电子差速公式（$\delta < 0$ 左转，$\delta > 0$ 右转，前进/倒车通用）：
  $$k = \frac{W \tan\delta}{2L}, \quad v_L = v(1 + k), \quad v_R = v(1 - k)$$
- 满舵 $40^\circ$ 时 $k \approx 0.422$，外侧轮 $1.42\,v$、内侧轮 $0.58\,v$；超限时双轮等比例缩放保持转弯半径不失真。
- 后双轮 100 Hz 独立速度闭环 PID + 编码器一阶低通滤波；停止采用 CP2119 300 ms 电子刹车后自动释放滑行并回正前轮。

### 2. 红外自动环境光扣除 & 白底/黑底定点定阈值
- 切入屏幕「循迹」或「红外校准」页自动开启红外补光，离开自动熄灭省电。
- **环境校准 (`CAL,ENV`)**：STM32 自动关灯 20 ms → 各路连采 16 次求环境光均值 `env_base[0..7]` → 自动重新开灯，实时输出净反射值 `max(0, lit[i] - env_base[i])`。
- **白底/黑底定点定阈值 (`CAL,WHITE` / `CAL,BLACK`)**：放白底点「采白底」（中间 6 路截尾均值），放黑底或黑线上点「采黑底」（最暗 2 路均值，同时兼容整块黑底与单条黑胶带），两边采完自动取中点更新阈值。

### 3. 舵机三点限位校准（左限位 / 中位 / 右限位）
- 分别标定 **左限位 / 中位 / 右限位** 脉宽并持久化至 Flash，自动适配装歪、不对称与正反装，底层严格限幅防止顶死堵转。
- 屏幕滑条已与实机转向同向对齐（往左拖左转、往右拖右转）。

---

## 快速上手：校准与调试顺序

1. **红外校准**：`循迹` → `红外校准 >` → 点 **`环境`**（自动关灯去环境光）→ 放白底点 **`采白底`** → 放黑底/黑线点 **`采黑底`** → 点 **`保存`**。
2. **舵机限位校准**：`舵机` → 拖动滑条及 `< / >` 分别找到中位、左限位、右限位，依次点 **`设为中位`** / **`设左限位`** / **`设右限位`** → 点 **`测左限` / `回中位` / `测右限`** 确认不顶死 → 点 **`保存`**。
3. **巡线与调参**：先在 `调参 → 速度` 将 `巡线速度` 设为 `250~350 mm/s`，再在 `调参 → 转向` 微调 `Kp / Kd`（默认 `0.85 / 0.35`），满意后点 **`保存`**。

---

## 编译与烧录

### STM32（`Car_Project`）
依赖：STM32CubeCLT（`arm-none-eabi-gcc` + `cmake` + `ninja`）与 `openocd`（CMSIS-DAP）。

```bash
cd Car_Project
cmake --preset Debug
cmake --build --preset Debug
openocd -f interface/cmsis-dap.cfg -f target/stm32g0x.cfg \
  -c "program build/Debug/Car_Project.elf verify reset exit"
```

### ESP32-S3（`ESP32_UI`）
依赖：ESP-IDF v6.0.1（`esp32s3` 目标）与 LVGL v9.2.2。首次克隆后先拉取 LVGL 到 `ESP32_UI/components/lvgl`：

```bash
git clone --depth 1 -b v9.2.2 https://github.com/lvgl/lvgl.git ESP32_UI/components/lvgl
rm -rf ESP32_UI/components/lvgl/.git ESP32_UI/components/lvgl/idf_component.yml

cd ESP32_UI
idf.py -p /dev/cu.usbmodem1101 build flash
```

### 全平台网页上位机（`reach_car_ble_ui` — Wi-Fi & BLE 双模）
- **手机 / iPad / 平板 / 电脑（100% 全平台零安装）**：连接小车 Wi-Fi 热点 **`Reach_Car`**（密码 **`12345678`**），任意浏览器打开 **`http://192.168.4.1`** 自动建立 WebSocket 实时连接（内置在 ESP32 Flash 中，断网赛场也能秒开）。
- **电脑 Chrome / Edge 联网模式**：也可直接打开 `reach_car_ble_ui/index.html`（或部署在 Cloudflare Pages 的 HTTPS 地址），切换至 **BLE 蓝牙**直连 `Reach_Car`。
- 支持：阿克曼摇杆 / `W/A/S/D` 键盘遥控、双轮速度实时波形图、8 路红外校准、舵机三点限位校准、PID/速度在线调参、串口终端日志。

更多串口协议细节请参阅 [Car_Project/PROTOCOL.md](Car_Project/PROTOCOL.md)，ESP32 端说明请参阅 [ESP32_UI/README.md](ESP32_UI/README.md)，上位机说明请参阅 [reach_car_ble_ui/README.md](reach_car_ble_ui/README.md)。


## 操作保护更新与验证

本轮先修复操作逻辑：急停锁定与显式解除、遥控帧超时停车、停车后校准/保存、恢复控制参数时保留硬件校准、主控状态过期提示。屏幕底部各页面保留急停入口，仪表页可解除急停；网页按“松开输入 → 解除急停 → 重新启动”操作。

STM32、ESP32 与网页需成套更新。只更新网页时，旧 STM32 缺少 `SAFE` 状态，网页会禁止启动并提示更新主控。网页源修改后需要重新生成内置 Gzip：

```bash
python3 -c "import gzip,pathlib; p=pathlib.Path('reach_car_ble_ui/index.html'); pathlib.Path('ESP32_UI/main/web_ui.html.gz').write_bytes(gzip.compress(p.read_bytes(), compresslevel=9, mtime=0))"
sh tests/run_control_safety.sh
```

主机回归使用真实状态机、协议、控制器及参数源码，以硬件桩验证急停后旧帧、解除条件、心跳超时、校准互斥、恢复保留校准与保存前停车检查。它不证明实际刹车距离、机械限位或触摸效果；上板验证仍需检查。

新增文案后运行 `python3 tools/generate_ui_fonts.py` 更新屏幕字库（依赖 Pillow 与 macOS STHeiti Medium），再运行 `python3 tests/test_ui_font_coverage.py` 检查三种字号的汉字、全角标点与单位符号覆盖。完整分步校准向导、普通/高级模式和多端控制权仲裁仍待后续实现。
