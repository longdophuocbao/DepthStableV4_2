# Hệ Thống Giám Sát Cảm Biến Và Điều Khiển Động Cơ Tractor (Tractor Monitor & Control)

Hệ thống thu thập dữ liệu cảm biến chính xác cao (tần số lấy mẫu 100Hz) sử dụng board **ESP32** kết hợp với module chuyển đổi ADC 24-bit chuyên dụng **ProtoCentral ADS1220**. Dự án tích hợp bảng điều khiển giao diện web (Web Dashboard) hiển thị thời gian thực và điều khiển tốc độ động cơ qua cổng nối tiếp (COM Port) sử dụng Web Serial API.

---

## 🛠️ Thành Phần Hệ Thống & Sơ Đồ Đấu Nối

### 1. Phần Cứng Sử Dụng:
- **MCU**: ESP32 (ví dụ: DOIT ESP32 DevKit V1)
- **ADC**: ProtoCentral ADS1220 24-bit ADC (giao tiếp SPI)
- **Cảm biến**:
  - **WDD35D**: Cảm biến góc xoay tay nâng hạ (Lifting Arm).
  - **Linear Potentiometer 1**: Đo vị trí tấm chắn bùn sau (Tailboard).
  - **Linear Potentiometer 2**: Đo độ sâu cày xới (Plowing Depth).
  - **Motor Speed Sensor**: Đo điện áp xung phát ra để tính vận tốc quay trục động cơ (RPM).
- **Cơ cấu chấp hành**: Mạch công suất điều khiển động cơ nhận tín hiệu PWM từ ESP32.

### 2. Sơ Đồ Đấu Nối Chân (Pinout):

| Thiết bị | Chân ESP32 | Chức năng | Mô tả |
| :--- | :--- | :--- | :--- |
| **ADS1220** | GPIO 5 | **CS** | Chip Select |
| **ADS1220** | GPIO 4 | **DRDY** | Data Ready Indicator |
| **ADS1220** | GPIO 18 | **SCLK** | SPI Clock (VSPI) |
| **ADS1220** | GPIO 19 | **MISO** | SPI Master In Slave Out (VSPI) |
| **ADS1220** | GPIO 23 | **MOSI** | SPI Master Out Slave In (VSPI) |
| **ADS1220** | - | **AVDD / VREF** | Nối nguồn 5V làm điện áp tham chiếu ngoại |
| **Motor Drive** | GPIO 25 | **PWM Out** | Tín hiệu điều xung điều tốc động cơ |
| **Motor Drive** | GPIO 26 | **Dir Out** | Tín hiệu kích đảo chiều (HIGH=Tiến, LOW=Lùi) |
| **Limit Switch** | GPIO 32 | **Limit Fwd In** | Ngắt ngoài giới hạn hành trình Tiến (Up) |
| **Limit Switch** | GPIO 33 | **Limit Rev In** | Ngắt ngoài giới hạn hành trình Lùi (Down) |

---

## ⚙️ Chế Độ Truyền Nhận Dữ Liệu (Communication Mode)

Firmware hỗ trợ **2 chế độ truyền nhận** loại trừ nhau, được chọn bằng cách bật/tắt `#define` trong file [`src/config.h`](src/config.h):

| Macro | Trạng thái mặc định | Mô tả |
| :--- | :--- | :--- |
| `USE_WEB_DASHBOARD` | **Tắt** (comment) | Giao tiếp qua **UART0 (USB)** với Web Dashboard trên PC |
| `USE_SERIAL2_PANEL` | **Bật** | Giao tiếp qua **UART2** với bảng điều khiển vật lý **GateWifiButton_2** |

> **Lưu ý**: Chỉ được bật **một** trong hai option tại một thời điểm. Mở [`src/config.h`](src/config.h) và chỉnh sửa dòng `#define` tương ứng để chuyển chế độ, sau đó **Build & Upload** lại firmware.

### 1. Chế độ `USE_WEB_DASHBOARD` (Qua USB – PC)
- Dữ liệu cảm biến gửi qua **Serial0 (USB)** ở tần số **100Hz** theo giao thức nhị phân.
- PC phản hồi lệnh điều khiển động cơ thủ công (PWM + chiều quay) ngược chiều qua cùng cổng COM.
- Giao diện người dùng: file [`data/index.html`](data/index.html) mở trực tiếp trên trình duyệt Chrome/Edge bằng **Web Serial API**.
- Tác vụ FreeRTOS tương ứng: **`SerialCommTask`** chạy trên Core 1.

### 2. Chế độ `USE_SERIAL2_PANEL` (Qua UART2 – Bảng điều khiển)
- Dữ liệu telemetry gửi qua **Serial2 (UART2)** ở tần số **20Hz** tới bảng điều khiển vật lý **GateWifiButton_2**.
- Bảng điều khiển gửi lại gói lệnh điều khiển toàn bộ tham số bộ điều khiển PID-SMC (chế độ, setpoint, hệ số Kp/Ki/Kd, mô hình…) ở tần số **100Hz**.
- Chân UART2 sử dụng:

  | Chân ESP32 | Chức năng |
  | :--- | :--- |
  | **GPIO 16** | RXD2 (nhận lệnh từ bảng) |
  | **GPIO 17** | TXD2 (gửi telemetry tới bảng) |

- Tác vụ FreeRTOS tương ứng: **`Serial2CommTask`** chạy trên Core 1.

---

## 🧠 Kiến Trúc Đa Nhân Song Song (Dual-Core Multitasking)

Để đảm bảo tần số lấy mẫu 100Hz chính xác tuyệt đối và không bị trễ bởi các tác vụ truyền thông, chương trình sử dụng hệ điều hành thời gian thực **FreeRTOS** để chia việc chạy song song trên 2 nhân của ESP32:
- **Core 0 (Sensor Read Task)**: Chuyên trách việc giao tiếp SPI để đọc dữ liệu thô từ chip ADC 24-bit ADS1220 (chạy ở mức ưu tiên cao hơn, định kỳ mỗi 10ms).
- **Core 1 (SerialCommTask / Serial2CommTask)**: Đảm nhận việc truyền nhận dữ liệu theo chế độ đã chọn — gửi gói tin cảm biến lên PC (Web Dashboard) **hoặc** giao tiếp toàn bộ tham số điều khiển với bảng GateWifiButton_2 (chạy định kỳ mỗi 10ms).
- **Thread-Safety**: Dữ liệu cảm biến truyền giữa 2 Core thông qua một cấu trúc gói tin dùng chung được bảo vệ bằng cơ chế **Mutex Semaphore (`packetMutex`)** giúp triệt tiêu hoàn toàn khả năng xung đột bộ nhớ.

---

## 📁 Cấu Trúc Mã Nguồn ESP32 (Firmware Directory Structure)

Mã nguồn C++ trên ESP32 đã được phân tách từ một file lớn duy nhất thành các module nhỏ giúp dễ dàng bảo trì và phát triển:
- **`src/config.h`**: Định nghĩa phần cứng, cấu hình chân GPIO, dải PWM, đảo chiều cảm biến và khai báo đối tượng ADS1220 dùng chung.
- **`src/serial_packets.h`**: Chứa cấu trúc các gói tin giao tiếp nhị phân (`SensorPacket`, `ControllerTelemetryPacket`, `ControllerParamsPacket`, `ControllerConfigPacket`) cùng các hàm tính toán checksum gói.
- **`src/filters.h`**: Chứa định nghĩa các bộ lọc số xử lý tín hiệu: bộ lọc thông thấp bậc 2 (`LPF2ndOrder`), bộ lọc trung vị khử nhiễu gai (`MedianFilter`), và bộ lọc tạo quỹ đạo trơn tham chiếu (`ReferenceFilter`).
- **`src/model.h` & `src/model.cpp`**: Mô hình toán quán tính trễ bậc 1 (`FirstOrderIntegratedModelWithDelay`) dùng trong thuật toán Smith Predictor của bộ điều khiển.
- **`src/controller.h` & `src/controller.cpp`**: Khai báo và định nghĩa thuật toán điều khiển PID-SMC chính (`runController()`), hàm truyền động phần cứng (`driveActuator()`), hàm ước lượng hình học cày xới và phân bổ các biến điều khiển.
- **`src/main.cpp`**: Điểm khởi tạo hệ thống, đăng ký các chân ngắt ngoài (limit switches ISRs), tạo Mutex và khởi tạo 2 tác vụ FreeRTOS song song đa nhân (`SensorReadTask` và `SerialCommTask`).

---

## 📊 Bản Đồ Kênh Cảm Biến & Quy Đổi Vật Lý

Tất cả 4 kênh ADC đều được cấu hình ở chế độ đọc **Single-Ended (Đơn cực)** với điện áp tham chiếu ngoại **VREF = AVDD = 5V**:

1. **Kênh 0 (AIN0)**: Đọc cảm biến góc **WDD35D**
   - Giá trị vật lý: Góc quay tay nâng từ `0.0°` đến `360.0°`.
2. **Kênh 1 (AIN1)**: Đọc **Biến trở Linear 1**
   - Giá trị vật lý: Độ mở tấm chắn bùn sau (Tailboard) từ `0.0%` đến `100.0%`.
3. **Kênh 2 (AIN2)**: Đọc **Biến trở Linear 2**
   - Giá trị vật lý: Độ sâu cày xới (Depth) từ `0.0%` đến `100.0%`.
4. **Kênh 3 (AIN3)**: Đọc cảm biến **Vận tốc động cơ (RPM)**
   - Giá trị vật lý: Tính toán từ điện áp đo được (0V - 5V) sang tốc độ vòng quay từ `0` đến `60,000 RPM`.

---

## 🔌 Giao Thức Truyền Nhận (Serial Binary Protocol)

Để tăng tốc độ truyền nhận và tối ưu băng thông đường truyền, hệ thống sử dụng giao thức truyền nhận dạng **nhị phân (Binary)** thay thế cho JSON. Cấu trúc giao thức phụ thuộc vào chế độ đã chọn.

---

### Chế độ `USE_WEB_DASHBOARD` (UART0 – USB)

#### 1. ESP32 → PC (Dữ liệu Cảm biến – 20 Bytes)
Tần số gửi: **100Hz** (mỗi 10ms). Header: `0x55 0x55`.

| Vị trí Byte | Kiểu dữ liệu | Tên trường | Ý nghĩa | Giá trị |
| :--- | :--- | :--- | :--- | :--- |
| `0` | `uint8_t` | Header 1 | Nhận diện bắt đầu gói | `0x55` |
| `1` | `uint8_t` | Header 2 | Nhận diện bắt đầu gói | `0x55` |
| `2 - 5` | `int32_t` | ch0 | Giá trị raw ADC Kênh 0 | 0 đến 8,388,607 (24-bit) |
| `6 - 9` | `int32_t` | ch1 | Giá trị raw ADC Kênh 1 | 0 đến 8,388,607 (24-bit) |
| `10 - 13` | `int32_t` | ch2 | Giá trị raw ADC Kênh 2 | 0 đến 8,388,607 (24-bit) |
| `14 - 17` | `int32_t` | ch3 | Giá trị raw ADC Kênh 3 | 0 đến 8,388,607 (24-bit) |
| `18` | `uint8_t` | limitStatus | Trạng thái công tắc giới hạn | Bit 0: Fwd, Bit 1: Rev |
| `19` | `uint8_t` | checksum | Tổng kiểm tra gói tin | `SUM(Byte 0 → Byte 18) & 0xFF` |

#### 2. PC → ESP32 (Lệnh điều khiển Động cơ thủ công – 4 Bytes)
Gửi đi khi người dùng thay đổi giá trị thanh trượt hoặc chiều quay (Throttled tối đa 20Hz).

| Vị trí Byte | Kiểu dữ liệu | Giá trị | Ý nghĩa |
| :--- | :--- | :--- | :--- |
| `0` | `uint8_t` | `0x5A` | Ký tự bắt đầu lệnh (Start Marker) |
| `1` | `uint8_t` | `0` đến `255` | Giá trị tốc độ PWM cần thiết lập |
| `2` | `uint8_t` | `0` hoặc `1` | Chiều quay động cơ (1 = Tiến, 0 = Lùi) |
| `3` | `uint8_t` | `0xA5` | Ký tự kết thúc lệnh (End Marker) |

---

### Chế độ `USE_SERIAL2_PANEL` (UART2 – Bảng GateWifiButton_2)

Header chung cho cả 2 chiều: `0xAA 0x55`. Checksum: **XOR** toàn bộ mảng `values`.

#### 1. ESP32 → Bảng điều khiển (`SerialTelemetry` – 155 Bytes)
Tần số gửi: **20Hz** (mỗi 50ms). Chứa 38 giá trị `float` (4 bytes mỗi giá trị).

| Index `values[]` | Tên biến | Ý nghĩa |
| :--- | :--- | :--- |
| `[0]` | `millis()/1000` | Thời gian hệ thống (giây) |
| `[1]` | `g_y_pred` | Đầu ra dự đoán của mô hình (Smith Predictor) |
| `[2]` | `g_estimate_depth` | Độ sâu cày ước tính |
| `[3]` | `g_mode` | Chế độ điều khiển hiện tại |
| `[4]` | `raw_ch0` | Giá trị raw ADC kênh 0 (Lifting) |
| `[5]` | `g_liftingangle` | Góc tay nâng đã lọc (°) |
| `[6]` | `raw_ch1` | Giá trị raw ADC kênh 1 (Tailboard) |
| `[7]` | `g_tailboardangle` | Vị trí tấm chắn bùn đã lọc (%) |
| `[8]` | `g_dot_alpha_actual_raw` | Vận tốc góc thực tế thô |
| `[9]` | `g_depth_target` | Độ sâu mục tiêu |
| `[10]` | `g_setpoint` | Góc setpoint của bộ điều khiển |
| `[11]` | `g_dot_alpha_ref` | Vận tốc góc tham chiếu |
| `[12]` | `g_ddot_alpha_ref` | Gia tốc góc tham chiếu |
| `[13]` | `g_alpha_manual` | Góc thủ công |
| `[14]` | `g_omega_ref` | Tần số bộ lọc quỹ đạo tham chiếu |
| `[15]` | `g_e` | Sai số điều khiển |
| `[16]` | `g_de` | Đạo hàm sai số |
| `[17]` | `g_s` | Mặt trượt SMC |
| `[18]` | `g_u / 255` | Tín hiệu điều khiển tổng (chuẩn hóa) |
| `[19]` | `g_u_eq / 255` | Thành phần tương đương (chuẩn hóa) |
| `[20]` | `g_u_sw / 255` | Thành phần chuyển mạch (chuẩn hóa) |
| `[21]` | `g_u_sw_i / 255` | Thành phần tích phân chuyển mạch (chuẩn hóa) |
| `[22-26]` | `Kp, Ki, Kd, K1, K2` | Tham số bộ điều khiển PID-SMC |
| `[27-29]` | `K, tau1, L×1000` | Tham số mô hình quán tính trễ |
| `[30-31]` | `fc_lifting, fc_tailboard` | Tần số cắt bộ lọc cảm biến (Hz) |
| `[32-33]` | `offsetCh0, offsetCh1` | Offset hiệu chỉnh điểm 0 |
| `[34-37]` | `e_int, fc_de, sp_amp, sp_freq` | Tích phân lỗi, bộ lọc đạo hàm, biên độ/tần số xung |

#### 2. Bảng điều khiển → ESP32 (`SerialCommand` – 79 Bytes)
Tần số gửi: **100Hz** (mỗi 10ms). Chứa 19 giá trị `float`. Checksum: XOR.

| Index `values[]` | Ý nghĩa |
| :--- | :--- |
| `[0]` | Trạng thái chạy (run state: > 0.5 = bật) |
| `[1]` | Chế độ điều khiển (mode) |
| `[2]` | Độ sâu mục tiêu (depth target) |
| `[3]` | Góc thủ công (alpha manual) |
| `[4]` | Biên độ xung (sp_amp) |
| `[5]` | Tần số xung (sp_freq) |
| `[6-10]` | Kp, Ki, Kd, K1, K2 |
| `[11-13]` | K, tau1, L (ms) của mô hình |
| `[14-16]` | fc_lifting, fc_tailboard, fc_de (Hz) |
| `[17]` | omega_ref (tần số quỹ đạo tham chiếu) |
| `[18]` | u_direct chuẩn hóa [-1, 1] |

---

## 💻 Giao Diện Giám Sát Web Dashboard (`data/index.html`)

Được thiết kế dựa trên phong cách hiện đại Glassmorphism kết hợp hiệu ứng neon tối giản. Các chức năng chính bao gồm:
- **Kết nối cổng COM trực tiếp**: Sử dụng Web Serial API kết nối trực tiếp với ESP32 mà không cần cài đặt server hay ứng dụng trung gian (Yêu cầu trình duyệt Chrome, Edge hoặc Opera).
- **Giám sát trực quan**:
  - Kim chỉ thị góc quay WDD35D chuyển động mượt mà.
  - Thanh tiến trình trực quan cho 2 cảm biến Linear (Tailboard & Depth).
  - Vòng tua máy RPM đo vận tốc động cơ kèm hiển thị điện áp thực tế.
- **Ghi dữ liệu (Data Logging)**: Hỗ trợ ghi dữ liệu thực tế ở tần số **100Hz** trực tiếp sang bộ nhớ đệm, sau đó xuất ra file **CSV** để phân tích chuyên sâu (có hiển thị thời gian trôi qua chính xác dạng mili-giây).
- **Thống kê lỗi**: Đếm và hiển thị trực quan số lượng gói tin bị lỗi checksum (nếu có nhiễu trên đường truyền UART).
- **Cân chỉnh điểm 0 (Zero Calibration)**: Tích hợp nút **Set 0** và **Reset** cho từng kênh cảm biến. Khi nhấp **Set 0**, hệ thống sẽ lấy giá trị hiện tại làm mốc 0 vật lý và lưu trữ vào `localStorage` của trình duyệt để tự động áp dụng trong các lần chạy sau. Nút **Reset** dùng để xóa mốc hiệu chuẩn và trở về mặc định.
- **Điều khiển Động cơ**: Thanh gạt (Slider) tích hợp chuyển sắc neon đỏ-cam giúp tinh chỉnh chu kỳ nhiệm vụ PWM (0-255) cho ESP32.

### 🎛️ Phân Hệ Chẩn Đoán & Điều Khiển PID-SMC
Tab **Bộ điều khiển PID-SMC** tích hợp hệ thống chẩn đoán nâng cao với giao diện đồng bộ đầy đủ từ `MonitorControl.html`:
- **Giao diện cấu hình tham số động**: Sử dụng các thanh trượt range inputs điều chỉnh thông số hoạt động trực quan kèm giá trị hiển thị thời gian thực (độ sâu mục tiêu, góc thủ công, biên độ/tần số xung vuông và hình sin, điện áp trực tiếp).
- **Phân rã thành phần điều khiển u & s**:
  - Tự động tách mặt trượt $s$ thành các thành phần tỉ lệ $P$ ($K_p \cdot e$), tích phân $I$ ($K_i \cdot \dots$), và vi phân $D$ ($K_d \cdot \dot{e}$).
  - Sử dụng phương pháp sai phân số trên frontend để tìm các đạo hàm bậc cao của setpoint đã lọc, từ đó phân rã chính xác tín hiệu tương đương $u_{eq}$ thành các thành phần nhỏ ($\ddot{\alpha}_{ref}/b$, v.v.) và tín hiệu chuyển mạch $u_{sw}$ thành dạng tỉ lệ và tích phân của STA mà không cần cập nhật firmware ESP32.
- **Hệ thống 11 Biểu đồ chẩn đoán Realtime**:
  - Gồm 11 canvas riêng biệt vẽ liên tục: Đáp ứng độ sâu, Đáp ứng góc Alpha, Tổng tín hiệu điều khiển, Mặt trượt, Thành phần đóng góp mặt trượt, Tín hiệu tương đương, Thành phần tín hiệu tương đương, Tín hiệu chuyển mạch, Thành phần tín hiệu chuyển mạch, và các đồ thị so sánh tín hiệu Raw/Filter của Lifting và Tailboard.
- **Giới hạn tốc độ vẽ (Throttling)**: Biểu đồ được giới hạn tần suất vẽ lại ở mức **5Hz - 10Hz** (mỗi 10 gói dữ liệu) giúp triệt tiêu hoàn toàn nghẽn luồng xử lý chính (main thread) và tối ưu CPU của máy tính trong khi giữ chuyển động dữ liệu trơn tru.
- **Thời gian đáp ứng (Response Time)**: Tự động phát hiện và đo thời gian quá độ ổn định của góc Alpha và độ sâu mục tiêu thực tế kèm hiển thị trạng thái động chuyển màu.

---

## 🚀 Hướng Dẫn Cài Đặt Và Vận Hành

### Bước 1: Cài đặt và nạp chương trình cho ESP32
1. Mở thư mục dự án bằng **VS Code** có cài đặt tiện ích mở rộng **PlatformIO IDE**.
2. Nhấn nút **Build** (biểu tượng chữ V) dưới thanh trạng thái để biên dịch chương trình.
3. Kết nối ESP32 với máy tính qua cáp USB, sau đó nhấn **Upload** (biểu tượng mũi tên sang phải) để nạp code.

### Bước 2: Khởi chạy Giao diện giám sát trên PC
1. Đi tới thư mục `data/` trong thư mục dự án.
2. Click đúp vào file `index.html` để mở giao diện trên trình duyệt Chrome hoặc Edge.
3. Nhấp vào nút **Kết nối cổng COM** 🔌 trên thanh tiêu đề và chọn đúng cổng COM của ESP32.
4. Sau khi kết nối thành công:
   - Các chỉ số cảm biến sẽ bắt đầu thay đổi thời gian thực.
   - Nút **Ghi dữ liệu** ⏺️ và thanh **Điều khiển tốc độ động cơ** sẽ được kích hoạt để sử dụng.
   - Bấm **Ghi dữ liệu** để bắt đầu log, sau khi nhấn **Dừng**, trình duyệt sẽ tự động tải xuống file CSV kết quả.
