# Reach_Car 全平台上位机（Wi-Fi WebSocket + BLE 蓝牙双模）

单文件零依赖 HTML5 控制台，适配 **iPhone / iPad / 安卓 / 鸿蒙 / Mac / Windows / Linux** 全平台浏览器。

## 两种使用方式

### 1. Wi-Fi 热点模式（推荐，全平台通吃，含 iPhone / iPad Safari）
1. 将手机/平板/电脑连接小车 ESP32-S3 发出的热点：
   - **Wi-Fi 名称**：`Reach_Car`
   - **Wi-Fi 密码**：`12345678`
2. 任意浏览器访问：`http://192.168.4.1`（网页以 Gzip 形式内置在 ESP32 Flash 中，断网赛场也能秒开并自动连接 WebSocket）。

### 2. BLE 蓝牙模式（电脑 Chrome / Edge 联网调试免切 Wi-Fi）
- 将本目录部署到 HTTPS（如 Cloudflare Pages）或本地运行 `python3 -m http.server 8766` 访问 `http://127.0.0.1:8766`。
- 右上角选择 **`BLE 蓝牙 (Chrome)`** → 点击 **`连接`** → 选择 `Reach_Car`（`FFF0 / FFF1 / FFF2`）。

## 功能一览
- **遥控波形**：阿克曼虚拟摇杆（8% 中心死区、75 ms 节流、自动映射 ±40°）、电脑 `W/A/S/D` 键盘 + `Space` 急停、双轮实测/目标速度实时 Canvas 波形。
- **红外 / 舵机**：8 路红外净值实时柱状图 + 自动环境校准 / 白底黑底定点采阈值 + 前轮舵机三点限位校准（滑条与实机同向）。
- **PID 调参**：巡线速度、遥控上限、左/右后轮速度 PID、阿克曼转向 PD 在线读写、遥测周期切换与 Flash 保存。
- **串口终端**：原生 ASCII 指令收发、一键屏蔽 `STAT/TRK` 刷屏、HEX 查看。

## 同步更新到 ESP32 内置网页
修改 `index.html` 后，运行下面命令重新压缩并烧录 `ESP32_UI` 即可同步更新内置网页：
```bash
gzip -9 -c reach_car_ble_ui/index.html > ESP32_UI/main/web_ui.html.gz
```
