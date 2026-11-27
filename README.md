# 基于 STM32F407 的物联网数据采集终端

**多总线采集 · 边缘缓存 · MQTT 上云**

STM32F407VET6 上跑 FreeRTOS 的采集终端：1 Hz 读光照 → OLED 本地显示 + SPI Flash 结构化日志 +
自定义二进制协议应答 + WiFi/MQTT 上报。断网期间数据照常落盘，网络恢复后自动补传。

| 平台 | RTOS | 语言 | 联网 | 存储 |
|---|---|---|---|---|
| STM32F407VET6 @168 MHz | FreeRTOS 10.3.1（6 任务） | C99（HAL 驱动） | ESP-01S + 手写 MQTT 3.1.1 | W25Q64（8 MB SPI Flash） |

---

## 一、功能

- **采集**：BH1750 光照传感器，I2C1 @100 kHz，1 Hz 采样，0.1 lx 分辨率
- **显示**：0.96" SSD1306 OLED，四行（`LUX / THR / ALARM / 状态`），**数值变化才重绘**
- **报警**：低于阈值点亮 LED + 屏上 `ALARM ON` + 有源蜂鸣器间歇鸣叫
- **存储**：W25Q64 上 16 B 结构化日志，**环形 8160 条**（约 2.27 h），掉电不丢、开机回扫续写
- **协议**：USART2 自定义二进制帧，支持读数据 / 设阈值 / 读日志三条命令，C 与 Python 双实现对拍
- **配置持久化**：阈值存 Flash 参数区，**A/B 双备份**，掉电不丢、单份损坏可回退
- **看门狗**：IWDG 2 s，**多任务报活汇总**后判决，任一任务卡死即复位
- **上云**：每 5 s 向 MQTT broker 发一条 JSON，断网缓存、恢复补传

## 二、硬件与接线

| 外设 | 接口 / 引脚 | 说明 |
|---|---|---|
| 主控 | STM32F407VET6 | HSE 8 MHz → PLL 168 MHz / APB1 42 MHz / APB2 84 MHz |
| 光照传感器 | I2C1：PB6 (SCL) / PB7 (SDA) | BH1750，地址 `0x23`，模块自带 4.7 k 上拉 |
| OLED | I2C1：PB6 / PB7 | SSD1306，地址 `0x3C`，**与 BH1750 共总线 → 必须加锁** |
| SPI Flash | SPI1：PA5 (SCK) / PA6 (MISO) / PA7 (MOSI)，CS = **PB0** | W25Q64，mode 0，10.5 MHz |
| 协议串口 | USART2：PA2 (TX) / PA3 (RX) | 115200，接 USB-TTL，跑自定义帧 |
| WiFi | USART3：PB10 (TX) / PB11 (RX) | ESP-01S，115200，**VCC 接 5 V**（模块欠压会重启） |
| 调试串口 | USART1：PA9 / PA10 | 板载 CH340，一根 USB 线供电 + 打印 |
| LED | PE5（心跳） / PE6（报警） / PC13 | **低电平点亮** |
| 按键 | PE0 / PE1 | 按下接 GND |
| 蜂鸣器 | PB12 | 有源，200 ms 节拍 |

> ⚠️ 板载 CH340 带"一键下载"电路（`DTR# → Q1 → NRST`、`RTS# → Q2 → BOOT0`）。
> 串口工具若默认置位 DTR/RTS，会把 MCU **按在复位里**（现象：LED 不闪、串口无输出、按 RESET 也没用）。
> 解法：取消 DTR/RTS，或用 USART2 当调试口。

## 三、软件架构

```mermaid
flowchart LR
    subgraph 采集
        BH["BH1750<br/>0x23"] -->|I2C1 互斥量| LUX["Task_Lux<br/>P2 · 1 s"]
        LUX -->|临界区| SH["共享快照<br/>lux / thr / alarm"]
    end
    subgraph 本地
        SH -->|变化才刷| DISP["Task_Display<br/>P2 · 200 ms"]
        DISP -->|I2C1 互斥量| OLED["SSD1306<br/>0x3C"]
        LUX -->|队列 q_log 深 8| LOG["Task_Log<br/>P1"]
        LOG -->|SPI1 10.5 MHz| FLASH["W25Q64<br/>环形 8160 条"]
    end
    subgraph 对外
        PC["上位机 / USB-TTL"] <-->|USART2 帧| PROTO["Task_Proto<br/>P3 · 通知 + 50 ms"]
        NET["Task_Net<br/>P1 · 5 s"] -->|USART3 AT| ESP["ESP-01S"]
        ESP -->|MQTT QoS 0| BRK["broker.emqx.io"]
        FLASH -.->|断网补传最近 10 条| NET
    end
    WDT["Task_Wdt<br/>P1 · 200 ms"] -->|喂狗 + 心跳| IWDG["IWDG 2 s"]
```

| 任务 | 优先级 | 栈（字） | 触发 | 职责 | 共享对象 |
|---|:---:|:---:|---|---|---|
| `Task_Lux` | 2 | 256 | 1 s | 读 BH1750 → 写共享快照 → 塞日志 | I2C1（互斥量）、`g_lux`（临界区）、`q_log` |
| `Task_Display` | 2 | 256 | 200 ms | 值/阈值变化才刷 OLED 四行 | I2C1（互斥量）、共享快照 |
| `Task_Proto` | 3 | 384 | 任务通知 + 50 ms 兜底 | 收帧 → 解析 → 应答 | USART2 环形缓冲 |
| `Task_Log` | 1 | 256 | 队列阻塞 | 16 B 记录写 W25Q64 | SPI1、`q_log` |
| `Task_Wdt` | 1 | 192 | 200 ms | 汇总报活 + 心跳 LED + 喂狗 | IWDG、PE5 |
| `Task_Net` | 1 | 512 | 5 s | 连 WiFi/broker、组 JSON → MQTT、补传 | USART3、Flash 日志（读） |

**同步机制的选型依据**

| 机制 | 用在哪 | 为什么是它 |
|---|---|---|
| 互斥量 | I2C1 总线（OLED + BH1750） | 整次传输是 0.4~25 ms 的硬件动作，持锁期间要让出 CPU |
| 临界区 | 共享快照（几个字节） | 进出只有几条指令，用互斥量反而多一层开销 |
| 任务通知 | USART2 中断 → `Task_Proto` | 一对一，零额外 RAM，比二值信号量快 |
| 队列 | `Task_Lux → Task_Log`（深 8） | 吸收慢设备抖动：页写 3 ms、**扇区擦除 45 ms** |
| IWDG | 各任务报"最后报活时间戳" → 汇总判决 | 单看主循环还在跑就一直喂，发现不了某个任务卡死 |

## 四、三个关键实现

### 1. 环形日志 + 顺序磨损均衡（`app_log.c`）

- 每扇区 **16 B 头 + 255 条记录**，头里 `magic=0x5AA5 / seq / crc`，**`seq` 最大者为当前扇区** → 上电靠头部即可恢复到断点。
- 只维护**一个状态 `s_n`（累计写入条数）**：`sector=(n/255)%32`、`slot=n%255`、`seq=n/255+1`。
  镜像状态越少，掉电时能出错的组合越少。
- 写满不停：擦最旧扇区继续写（32 扇区顺序轮转），实测连续覆盖 **4.61 圈 / 148 次擦除**。
- 注意 **`valid ≠ 容量`**：擦一个整扇区一次性丢 255 条，故 `valid = n − ((n−1)/255 − 31)×255`。

### 2. A/B 双备份参数区（`app_param.c`）

- 扇区 0 / 1 各 32 B（`magic / ver / seq / thresh10 / flags / crc`），CRC 只算前 16 B。
- 保存顺序：**擦「另一份」→ 写 → 回读校验 → 才算切换**。任一步掉电，旧那份始终完整。
- 实测覆盖 6 种掉电场景：全新、连写两次、破坏 A、修复 A、两份全坏、首次落盘。
- `AppParam_Init()` **只读不擦写** —— 擦除要等 Flash BUSY，在调度器启动前做会抬 BASEPRI 卡死。

### 3. 手写 MQTT 与断网补传（`app_net.c` / `esp8266.c`）

- 不依赖 AT 固件自带的 MQTT 指令（各版本行为不一致），**自己拼 MQTT 3.1.1 的 CONNECT / PUBLISH**，QoS 0。
- `SEND OK` 只代表数据进了 TCP 栈，不代表发完：每条之间留 50 ms，失败退避 200 ms 重试 3 次。
- 断网缓存**复用环形日志**：恢复后补传最近 10 条并置 `bf=1`，之后 `bf=0` 走实时上报。

## 五、自定义协议

```
+--------+---------+---------+---------------+-----------+
| 0xAA55 |  CMD(1) |  LEN(1) |   PAYLOAD(n)  |  CRC16(2) |
+--------+---------+---------+---------------+-----------+
  帧头      命令      长度       载荷            校验
```

CRC 范围是 **`CMD + LEN + PAYLOAD`**，**帧头 `AA 55` 不参与**；CRC16/MODBUS，低字节在前。

| CMD | 功能 | 请求 | 应答 |
|:---:|---|---|---|
| `0x01` | 读数据 | 无（LEN 必须 0） | `lux(float LE,4) + alarm(1) + thresh(uint16 LE,2)` = 7 B |
| `0x02` | 设阈值 | `thresh uint16 LE`（1~10000） | 原样回显 2 B；非法回 `0xFF` |
| `0x03` | 读日志 | `起始序号 uint16 LE + 条数 uint8` | `条数(1) + N×16 B`，N ≤ 3 |

日志记录 16 B（与 Flash 里的字节布局一致）：
`magic(2) / seq(2) / tick(4) / lux10(2) / thresh10(2) / flags(1) / rsvd(1) / crc(2)`，小端。

## 六、资源占用

| 项 | 实测值 | 占比 |
|---|---|---|
| Flash | **48 124 B（47.0 KB）** | 512 KB 的 9.2 % |
| 静态 RAM | **20 928 B（20.4 KB）** | 128 KB SRAM 的 ≈16 %（含 `ucHeap[16384]`，6 个任务栈由此切分） |
| CCMRAM | 0 B | 64 KB 未使用 |

## 七、目录结构

```
.
├── Core/Src/            # 应用层 app_*.c、protocol.c、驱动 bh1750/oled/w25q64/esp8266
├── Core/Inc/            # 对应头文件；esp8266.h 里是 WiFi/MQTT 配置（此处为占位符）
├── Core/Startup/        # 启动文件 startup_stm32f407vetx.s
├── Drivers/             # ST HAL + CMSIS（CubeMX 生成）
├── Middlewares/         # FreeRTOS 10.3.1（CubeMX 生成）
├── tools/
│   ├── protocol/        # 上位机侧联调脚本（Python）+ 免安装组帧工具
│   └── oled_font/       # OLED 字模生成脚本
├── F407_IoT_Edge_Terminal_v1.ioc         # CubeMX 配置，改外设从这儿重新生成
└── STM32F407VETX_FLASH.ld / _RAM.ld      # 链接脚本
```

## 八、编译与烧录

1. **导入**：STM32CubeIDE → `File → Open Projects from File System…` → 选仓库根目录（有 `.project` 的那层）
   （`Debug/` 构建目录不在仓库里，首次 Build 会自动重建）。
2. **编译**：`Project → Build Project`，预期 0 error 0 warning。
3. **配置 WiFi**：改 `Core/Inc/esp8266.h` 里的 `ESP_WIFI_SSID` / `ESP_WIFI_PWD`
   （仓库里是 `YOUR_SSID` / `YOUR_PASSWORD` 占位符，**不填就连不上**）。
4. **烧录**：ST-Link 四线（SWCLK / SWDIO / GND / 3.3V）。若报 `Target no device found`，
   拉高 BOOT0 并在 CubeIDE 里选 `Connect under Reset`，连上后立即下载；成功一次后 SWD 锁即解除。
5. **验证**：OLED 显示四行，PE5 心跳闪烁；USART2 用串口工具发帧（**必须勾「HEX 发送」**，否则 ASCII 会被协议层静默丢弃）。

## 九、上位机工具

| 脚本 | 用途 | 示例 |
|---|---|---|
| `tools/protocol/pc_link.py` | 组帧 / 发帧 / 解析应答 / **CRC 与解帧自检** / 日志分页读 | `python pc_link.py --selftest`、`--port COM5 --demo` |
| `tools/protocol/生成帧.bat` | 不装 Python 也能用的同名工具（双击运行，内部仍是 Python） | 双击 → 按提示选功能 |
| `tools/protocol/mqtt_pc.py` | PC 端 MQTT 订阅（也可用浏览器 MQTTX Web 代替） | `python mqtt_pc.py` |
| `tools/oled_font/gen_oled_font.py` | 生成 `oled_font.c` 的 8×16 字模（依赖 Pillow） | `python gen_oled_font.py` |

MQTT 订阅地址：broker `broker.emqx.io:1883`，topic `stm32/<芯片唯一ID>/lux`，
payload 形如 `{"lux":523,"thr":300,"alarm":0,"logs":8160,"seq":1024,"bf":0}`。

## 十、已知限制

| 项 | 现状 | 后续方向 |
|---|---|---|
| 只采集一种物理量 | BH1750 单传感器 | 增加 ADC 或第二类总线传感器 |
| 日志为覆盖式 | 8160 条 ≈ 2.27 h 窗口 | 压缩或分级存储 |
| MQTT 仅 QoS 0 | 无消息确认，靠补传兜底 | QoS 1 + 本地待确认队列 |
| 无 OTA | 只能 SWD 烧录 | 用空闲扇区做 A/B 升级 |
| 未用 DMA | 逐字节中断收包，CPU 占用约 3 % | 已做过六方案对比，收益不抵复杂度，暂不引入 |
