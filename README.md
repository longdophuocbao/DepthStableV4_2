# Hệ Thống Điều Khiển Độ Sâu Cày Xới Tractor (Tractor Depth Control System)

Hệ thống điều khiển tự động độ sâu cày xới sử dụng board **ESP32** kết hợp ADC 24-bit **ProtoCentral ADS1220** và thuật toán điều khiển **PID-SMC (Sliding Mode Control)** với **Smith Predictor**. Tần số vòng điều khiển: **100Hz**. Giao tiếp vật lý qua **UART2** với bảng điều khiển **GateWifiButton_2**.

---

## 🛠️ Thành Phần Hệ Thống & Sơ Đồ Đấu Nối

### Phần Cứng Sử Dụng

- **MCU**: ESP32 (DOIT ESP32 DevKit V1)
- **ADC**: ProtoCentral ADS1220 24-bit (giao tiếp SPI)
- **Cảm biến**:
  - **WDD35D**: Cảm biến góc xoay — đo góc tay nâng hạ (Lifting Arm), kênh AIN0.
  - **Linear Potentiometer**: Đo vị trí tấm chắn bùn sau (Tailboard), kênh AIN1.
- **Cơ cấu chấp hành**: H-bridge 2 kênh PWM độc lập điều khiển xy-lanh thủy lực.

### Sơ Đồ Đấu Nối Chân (Pinout)

| Thiết bị | Chân ESP32 | Chức năng | Mô tả |
| :--- | :--- | :--- | :--- |
| **ADS1220** | GPIO 5 | **CS** | Chip Select SPI |
| **ADS1220** | GPIO 4 | **DRDY** | Data Ready Indicator |
| **ADS1220** | GPIO 18 | **SCLK** | SPI Clock (VSPI) |
| **ADS1220** | GPIO 19 | **MISO** | SPI MISO (VSPI) |
| **ADS1220** | GPIO 23 | **MOSI** | SPI MOSI (VSPI) |
| **ADS1220** | — | **AVDD / VREF** | Nguồn 5V làm điện áp tham chiếu |
| **H-Bridge** | GPIO 25 | **PWM IN1** | Kênh PWM chiều thuận |
| **H-Bridge** | GPIO 26 | **PWM IN2** | Kênh PWM chiều nghịch |
| **Limit Switch** | GPIO 33 | **Fwd Limit** | Công tắc giới hạn hành trình Tiến (Up) — Đọc mức logic trực tiếp 100Hz |
| **Limit Switch** | GPIO 32 | **Rev Limit** | Công tắc giới hạn hành trình Lùi (Down) — Đọc mức logic trực tiếp 100Hz |
| **Motor Driver** | GPIO 13 | **Speed Pulse** | Ngắt đọc xung vận tốc động cơ |
| **GateWifiButton_2** | GPIO 16 | **RXD2** | Nhận lệnh từ bảng điều khiển |
| **GateWifiButton_2** | GPIO 17 | **TXD2** | Gửi telemetry tới bảng điều khiển |

---

## ⚙️ Chế Độ Giao Tiếp

Firmware sử dụng **`USE_SERIAL2_PANEL`** — giao tiếp qua **UART2** với bảng điều khiển vật lý **GateWifiButton_2**. Cấu hình trong [`src/config.h`](src/config.h):

```c
#define USE_SERIAL2_PANEL   // Bật giao tiếp UART2
// #define USE_OTA          // Tùy chọn: nạp firmware không dây
```

---

## 🔌 Giao Thức Serial2 (Binary Protocol)

Header chung cả 2 chiều: `0xAA 0x55`. Checksum: **XOR** toàn bộ mảng `values[]`.

### 1. ESP32 → Bảng điều khiển (`SerialTelemetry` – 27 Bytes)

Tần số gửi: **20Hz** (mỗi 50ms). Chứa **5 giá trị `float`** thiết yếu:

| Byte | Nội dung |
| :--- | :--- |
| `0` | Header `0xAA` |
| `1` | Header `0x55` |
| `2–5` | `values[0]` — **mode** (chế độ điều khiển hiện tại) |
| `6–9` | `values[1]` — **estimate_depth** (độ sâu cày ước tính, cm) |
| `10–13` | `values[2]` — **lift_filtered** (góc tay nâng đã lọc, °) |
| `14–17` | `values[3]` — **tail_filtered** (góc tấm chắn bùn đã lọc, °) |
| `18–21` | `values[4]` — **depth_target** (độ sâu mục tiêu, cm) |
| `22` | Checksum (XOR của 20 bytes values) |

### 2. Bảng điều khiển → ESP32 (`SerialCommand` – 11 Bytes)

Tần số gửi: tuỳ bảng. Chứa **2 giá trị `float`**:

| Byte | Nội dung |
| :--- | :--- |
| `0` | Header `0xAA` |
| `1` | Header `0x55` |
| `2–5` | `values[0]` — **mode** (chế độ điều khiển mong muốn) |
| `6–9` | `values[1]` — **depth_target** (độ sâu mục tiêu mong muốn, cm) |
| `10` | Checksum (XOR của 8 bytes values) |

### Bảng Chế Độ Điều Khiển (mode)

| Giá trị `mode` | Tên | Ý nghĩa | `run_state` |
| :---: | :--- | :--- | :---: |
| `0` | **Auto** | Điều khiển tự động theo `depth_target` (PID-SMC) | `true` |
| `1` | **Manual** | Giữ góc `alpha_manual` cố định — motor dừng, preview setpoint | `false` |
| `2` | **Home** | Giảm lifting về 0 với PWM cố định đến khi chạm **Rev Limit Switch** | `true` |
| `3` | **Direct PWM** | Truyền tín hiệu `u_direct` trực tiếp lên H-Bridge | `true` |

---

## 🛡️ Cơ Chế An Toàn Giới Hạn Hành Trình (Limit Switch Safety)

Nhằm đảm bảo an toàn tuyệt đối cho cơ cấu cơ khí và tránh hiện tượng hệ thống bị tê liệt/kẹt chuyển động do nhiễu:

* **Đọc mức logic thời gian thực (Polling 100Hz):** Trạng thái công tắc giới hạn hành trình Tiến (GPIO 33) và Lùi (GPIO 32) được đọc trực tiếp bằng `digitalRead()` trong hàm `driveActuator()` ở chu kỳ 10ms (100Hz) của vòng điều khiển chính.
* **Loại bỏ hoàn toàn cơ chế cờ ngắt (No Interrupt Latches):** Không sử dụng ngắt cạnh xung (`CHANGE` ISR) hay biến cờ chốt (`limitFwdActive`, `limitRevActive`). Điều này triệt tiêu 100% rủi ro "kẹt cờ" (stuck flag) do hiện tượng rung tiếp điểm cơ khí (switch bouncing) hoặc nhiễu điện từ (EMI từ động cơ DC / PWM 20kHz).
* **Tương thích mạch điện trở kéo ngoài (External Pull-down/Pull-up):** Chân GPIO được cấu hình `pinMode(..., INPUT)` thuần, tận dụng điện trở kéo vật lý trên bo mạch để đảm bảo mức điện áp dứt khoát.
* **Tự động mở khóa 2 chiều an toàn:**
  * Khi chạm cữ Tiến (`fwdLimit == HIGH`), PWM chiều dương tự động bị cắt về `0.0f`, nhưng chiều âm vẫn được phép hoạt động để điều khiển lùi ra khỏi cữ.
  * Khi chạm cữ Lùi (`revLimit == HIGH`), PWM chiều âm tự động bị cắt về `0.0f`, chiều dương vẫn được phép hoạt động để tiến ra khỏi cữ.
  * Ngay khi cơ cấu thoát khỏi công tắc (`LOW`), chiều chuyển động bị khóa được mở lại tức thì trong chu kỳ 10ms tiếp theo mà không cần reset vi điều khiển.
* **Chế độ Về Gốc (Mode 2 - HOME):** Hệ thống tự động điều khiển lùi với tốc độ an toàn `-HOME_PWM_SPEED` cho đến khi chạm công tắc hành trình Lùi (Rev Limit), sau đó dừng động cơ và reset toàn bộ trạng thái tích phân PID-SMC.

---

## 🧠 Thuật Toán Điều Khiển PID-SMC

### Sơ Đồ Kiến Trúc

```
depth_target
     │
     ▼
[get_alpha_ref()]  ← liftingangle, tailangle (mode 0)
     │ alpha_ref_raw
     ▼
[ReferenceFilter]  ← Bộ lọc làm trơn quỹ đạo (ω_ref)
     │ α_ref, α̇_ref, α̈_ref
     ▼
[Smith Predictor]  ← Bù trễ thời gian L
     │ y_pred (góc dự đoán bù trễ)
     ▼
[PID-SMC Controller]
  s  = Kp·e + Ki·∫e + Kd·ė
  u_eq = −F / G          (thành phần tương đương)
  u_sw = (1/G)(−K1·√|s|·sgn(s) + ∫(−K2·sgn(s)))  (thành phần chuyển mạch STA)
     │ u = u_eq + u_sw
     ▼
[driveActuator()]  → PWM H-Bridge
```

### Tham Số Đã Tune (Cố Định Trong Firmware)

| Tham số | Giá trị | Ý nghĩa |
| :--- | :---: | :--- |
| `Kp` | `3.2` | Hệ số tỉ lệ mặt trượt |
| `Ki` | `0.02` | Hệ số tích phân mặt trượt |
| `Kd` | `1.0` | Hệ số vi phân mặt trượt |
| `K1` | `2.7` | Hệ số khuếch đại STA (Super-Twisting) |
| `K2` | `0.01` | Hệ số tích phân STA |
| `K` | `13.4` | Hệ số khuếch đại mô hình (gain) |
| `τ₁` | `0.49 s` | Hằng số thời gian mô hình |
| `L` | `0.10 s` | Thời gian trễ mô hình |
| `ω_ref` | `2.0 rad/s` | Tần số bộ lọc quỹ đạo tham chiếu |
| `fc_lift` | `5.0 Hz` | Tần số cắt lọc góc tay nâng |
| `fc_tail` | `5.0 Hz` | Tần số cắt lọc góc tấm chắn bùn |
| `fc_de` | `4.0 Hz` | Tần số cắt lọc đạo hàm sai số |

### Hàm Ước Lượng Độ Sâu

Mô hình hồi quy bậc 2 đa biến (đã tích hợp ràng buộc vật lý):

```
depth = 53.765 − 0.426·α + 1.484·β − 0.402·h
      + 0.0485·α² − 0.000737·α·β − 0.00101·β² + 0.000449·β·h − 0.000806·h²
      − 15.0
```

Trong đó: `α` = góc tay nâng (°), `β` = góc tấm chắn bùn (°), `h` = chiều cao mặt đất (mặc định `40`).

---

## 🗂️ Cấu Trúc Mã Nguồn

```
src/
├── config.h           — Cấu hình phần cứng: GPIO, PWM, tần số cắt sensor
├── serial_packets.h   — Struct gói tin Serial2: SerialTelemetry & SerialCommand
├── filters.h          — Bộ lọc số: LPF2ndOrder, MedianFilter, ReferenceFilter
├── model.h/.cpp       — Mô hình quán tính trễ bậc 1 (Smith Predictor)
├── controller.h/.cpp  — Thuật toán PID-SMC, driveActuator(), runController()
└── main.cpp           — FreeRTOS tasks, khởi tạo hệ thống, Serial2 I/O
```

| File | Vai trò |
| :--- | :--- |
| `config.h` | Pin mapping, PWM config, sensor limits, bật/tắt USE_SERIAL2_PANEL / USE_OTA |
| `serial_packets.h` | Định nghĩa `SerialTelemetry` (5 float) và `SerialCommand` (2 float) + hàm checksum XOR |
| `filters.h` | `LPF2ndOrder` (Butterworth bậc 2), `MedianFilter`, `ReferenceFilter` (bộ lọc ω²/(s²+2ζωs+ω²)) |
| `model.h/.cpp` | `FirstOrderIntegratedModelWithDelay` — mô phỏng hệ thống có trễ cho Smith Predictor |
| `controller.h/.cpp` | Hàm `runController()` chứa toàn bộ vòng điều khiển PID-SMC, `calculate_estimate_depth()`, `get_alpha_ref()` |
| `main.cpp` | `sensorReadTask` (Core 0, 100Hz), `serial2CommTask` (Core 1, 100Hz recv / 20Hz send) |

---

## 🏗️ Kiến Trúc Đa Nhân Song Song (Dual-Core FreeRTOS)

```
Core 0 — SensorReadTask (Priority 2, 100Hz)
  ├── Đọc ADS1220 kênh CH0 (Lifting) và CH1 (Tailboard) qua SPI
  ├── Áp dụng offset hiệu chuẩn + giới hạn vật lý
  ├── Lọc LPF2nd → g_lifting_filtered, g_tail_filtered
  └── Gọi runController() → tính u → driveActuator() → PWM H-Bridge

Core 1 — Serial2CommTask (Priority 1)
  ├── [100Hz] readSerial2Command() — nhận mode & depth_target từ bảng điều khiển
  └── [20Hz]  Gửi SerialTelemetry (mode, estimate_depth, lift, tail, depth_target)
```

> **Thread-Safety**: Tất cả biến chia sẻ giữa 2 Core được bảo vệ bằng **`g_mutex`** (FreeRTOS Mutex Semaphore). Timeout acquire: 5ms.

---

## 🚀 Hướng Dẫn Build & Upload

### Yêu cầu

- **VS Code** + tiện ích mở rộng **PlatformIO IDE**
- ESP32 kết nối qua cáp USB

### Các bước

```bash
# 1. Mở thư mục dự án trong VS Code (PlatformIO tự nhận diện platformio.ini)

# 2. Build firmware
# Nhấn nút ✓ (Build) trên thanh trạng thái PlatformIO

# 3. Upload lên ESP32
# Nhấn nút → (Upload) trên thanh trạng thái PlatformIO

# 4. (Tuỳ chọn) Xem log Serial
# Nhấn nút 🔌 (Serial Monitor) — Baud rate: 115200
```

### Cấu hình `platformio.ini`

```ini
[env:esp32doit-devkit-v1]
platform  = espressif32
board     = esp32doit-devkit-v1
framework = arduino
```

### Bật OTA (nạp không dây)

Bỏ comment `#define USE_OTA` trong [`src/config.h`](src/config.h), chọn chế độ AP hoặc Station:

```c
#define USE_OTA
#define OTA_WIFI_AP_MODE        // Tự phát AP "Tractor_AP_OTA" / "12345678"
// Hoặc Station mode: điền OTA_WIFI_SSID / OTA_WIFI_PASSWORD
```

---

## 📐 Hiệu Chuẩn Cảm Biến

Offset hiệu chuẩn điểm 0 được cấu hình trực tiếp trong [`src/controller.cpp`](src/controller.cpp):

```cpp
volatile float g_offsetCh0 = 1947410.0f;  // Offset raw ADC kênh 0 (Lifting)
volatile float g_offsetCh1 = 4231062.0f;  // Offset raw ADC kênh 1 (Tailboard)
```

Công thức quy đổi sang giá trị vật lý:

```
angle = ((raw_ADC − offsetCh) / 8388607) × SENSOR_LIMIT + userOffset
```

| Kênh | `SENSOR_LIMIT` | Đơn vị |
| :---: | :---: | :--- |
| CH0 (Lifting) | `345.0` | độ (°) |
| CH1 (Tailboard) | `250.0` | mm  |

> Kênh CH0 đảo chiều (`REVERSE_CH0 = 1`). Kênh CH1 không đảo (`REVERSE_CH1 = 0`).
