# ESP32_UI — ESP32-S3 2.8" 触控交互与 BLE 桥接固件

适配 **ES3C28P / ES3N28P**（ESP32-S3 + 2.8" ILI9341V IPS 320×240 横屏 + FT6336G 电容触摸），基于 **ESP-IDF v6.0.1** 与 **LVGL 9.2.2**。

## 架构与双核分工

- **Core 0**：
  - `app_uart_stm32.c`：`UART0`（`P2` 排针 `TX=GPIO43, RX=GPIO44`, `115200 8N1`）收发 STM32 遥测与控制指令。
  - `app_web_server.c`：Wi-Fi SoftAP 热点（SSID `Reach_Car`，密码 `12345678`，`http://192.168.4.1`）+ 内置 Gzip 压缩单页（`web_ui.html.gz`）+ `/ws` WebSocket 全速双向透传，全平台手机/iPad/电脑浏览器直连。
  - `app_ble_bridge.c`：NimBLE GATT 外设（广播名 `Reach_Car`，Service `0xFFF0`，Notify `0xFFF1`，Write `0xFFF2`），与 Wi-Fi 射频共存；所有无线客户端断开自动发 `S\r\n` 急停。
- **Core 1**：
  - `app_ui.c`：独占 LVGL 9 渲染任务（40 MHz SPI2 DMA + 双 `320×40` 内部 SRAM 行缓冲），5 个页面启动预建 + 50 ms 脏检查刷新。
  - `ui_font_cn.c`：4-bit 抗锯齿中文子集字库（12/14/16 px，STHeiti Medium 生成，自动回退 Montserrat）。

## 界面页面总览

1. **仪表**：左右轮实时速度条、目标速度、循迹偏差条、一键「自动巡线 / 待机滑行 / 急停」。
2. **循迹**：8 路净反射柱状图、红色阈值参考线、8 路黑白圆点、阈值微调、极性切换，以及独立子页 **「红外校准」**（`环境` / `采白底` / `采黑底` / `保存`）。
3. **舵机**：镜像对齐实机方向的脉宽滑条与微调、三点限位标定（`设左限位` / `设为中位` / `设右限位`）、快捷验证（`测左限` / `回中位` / `测右限`）与 `保存`。
4. **调参**：`速度` / `左PID` / `右PID` / `转向` 四个子页在线调参，支持 `同步`、`左->右` 一键复制与 `保存`。
5. **系统**：BLE 连接状态与收发包统计、3S 电池精确电压与百分比、背光亮度滑条、遥测频率切换、主控连接测试与恢复默认参数。

## 首次构建（离线拉取 LVGL 9.2.2）

为保持仓库精简，`components/lvgl/` 未纳入 Git 版本控制。首次克隆后执行：

```bash
git clone --depth 1 -b v9.2.2 https://github.com/lvgl/lvgl.git components/lvgl
rm -rf components/lvgl/.git components/lvgl/idf_component.yml
idf.py build
idf.py -p <PORT> flash
```

## 触摸校准说明

实测该 2.8" 模组 `FT6336G` 短轴有效原始坐标为 `raw_x ∈ [0, 220]`（非 `0..240`），已在 [main/bsp_touch.c](main/bsp_touch.c) 中做线性映射 `y = (220 - raw_x) * 239 / 220` 与 300 ms 复位稳定延时，全屏边缘按键均精准命中。
