# ProtoCentral ADS1220 24-bit ADC Breakout Board
[![Compile Examples](https://github.com/Protocentral/Protocentral_ADS1220/workflows/Compile%20Examples/badge.svg)](https://github.com/Protocentral/Protocentral_ADS1220/actions?workflow=Compile+Examples)

![ADS1220 Breakout](docs/images/ads1220_brk_0.jpg)

If you don't already have one, you can buy the ProtoCentral ADS1220 24-bit ADC Breakout Board from: [ProtoCentral(Worldwide)](https://protocentral.com/product/ads1220-24-bit-4-channel-low-noise-adc-breakout-board/)

Why would you need a 24-bit ADC? When 16-bit is just not enough.
If your design demands high precision analog measurements, this new breakout board for the ADS1220 24-bit Sigma-delta ADC can get the job done.
Most of the previously available 24-bit ADCs have been difficult to use since they require a separate voltage reference and a lot of external components among other things. The ADS1220 gets rid of almost all external components with an internal voltage reference and internal clock. This is one of the easiest to use 24-bit ADCs that we have come across.
We also provide the Arduino libraries for interfacing this chip with your Arduino. To install the library, download the zip file from our github site, rename it to ProtoCentral_ADS1220 and unzip this file in your Arduino libraries folder.

## Features

* Programmable Data Rates: Up to 2 kSPS
* Programmable Gain: 1 V/V to 128 V/V
* Low current : 250 uA
* Low-Noise: 90 nVRMS at 20 SPS

## Applications

* High Precision analog voltage measurement
* RTD interfacing
* High precision chemical sensors

## Wiring to your Arduino

|ADS1220 Pin | Pin Function         |Arduino Uno Pin Connection|
|-----------------|:--------------------:|-----------------:|
| DRDY            | Data ready Output pin|  D2              |             
| MISO            | Slave Out            |  D12             |
| MOSI            | Slave In             |  D11             |
| SCLK            | Serial Clock         |  D13             |
| CS              | Chip Select          |  D7              |
| DVDD            | Digital VDD          |  +5V             |
| DGND            | Digital Gnd          |  Gnd             |
| AN0-AN3         | Analog Input         |  Analog Input    |
| AVDD            | Analog VDD           |  -               |
| AGND            | Analog Gnd           |  -               |

  ** The example sketch is configured for internal Vref=2.048, provide the differential voltage across AN0 and AN1.

License Information
===================

![License](license_mark.svg)

This product is open source! Both, our hardware and software are open source and licensed under the following licenses:

Hardware
---------

**All hardware is released under the [CERN-OHL-P v2](https://ohwr.org/cern_ohl_p_v2.txt)** license.

Copyright CERN 2020.

This source describes Open Hardware and is licensed under the CERN-OHL-P v2.

You may redistribute and modify this documentation and make products
using it under the terms of the CERN-OHL-P v2 (https:/cern.ch/cern-ohl).
This documentation is distributed WITHOUT ANY EXPRESS OR IMPLIED
WARRANTY, INCLUDING OF MERCHANTABILITY, SATISFACTORY QUALITY
AND FITNESS FOR A PARTICULAR PURPOSE. Please see the CERN-OHL-P v2
for applicable conditions

Software
--------

**All software is released under the MIT License(http://opensource.org/licenses/MIT).**

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

Documentation
-------------
**All documentation is released under [Creative Commons Share-alike 4.0 International](http://creativecommons.org/licenses/by-sa/4.0/).**
![CC-BY-SA-4.0](https://i.creativecommons.org/l/by-sa/4.0/88x31.png)

You are free to:

* Share — copy and redistribute the material in any medium or format
* Adapt — remix, transform, and build upon the material for any purpose, even commercially.
The licensor cannot revoke these freedoms as long as you follow the license terms.

Under the following terms:

* Attribution — You must give appropriate credit, provide a link to the license, and indicate if changes were made. You may do so in any reasonable manner, but not in any way that suggests the licensor endorses you or your use.
* ShareAlike — If you remix, transform, or build upon the material, you must distribute your contributions under the same license as the original.

Please check [*LICENSE.md*](LICENSE.md) for detailed license descriptions.

Để giải thích tất cả các chức năng của thư viện Protocentral_ADS1220, chúng ta sẽ dựa trên tệp tiêu đề (Protocentral_ADS1220.h) và tệp thực thi (Protocentral_ADS1220.cpp).

  Thư viện này được chia thành các nhóm chức năng chính sau:

  1. Nhóm khởi tạo và cấu hình cơ bản
   * begin(uint8_t cs_pin, uint8_t drdy_pin): Khởi tạo giao tiếp SPI, thiết lập chân Chọn chip (CS) và chân Sẵn sàng dữ liệu (DRDY). Nó cũng thực hiện lệnh RESET chip về trạng thái mặc định.
   * ads1220_Reset(): Gửi lệnh reset mềm qua SPI để đưa tất cả các thanh ghi về giá trị mặc định.
   * Start_Conv(): Gửi lệnh bắt đầu chuyển đổi. Dùng khi chip ở chế độ Single-shot hoặc để bắt đầu chế độ Continuous.

  2. Nhóm thiết lập thông số đo (Thanh ghi)
   * set_data_rate(uint8_t datarate): Thiết lập tốc độ lấy mẫu (SPS - Samples Per Second). Tốc độ càng thấp thì độ nhiễu càng ít. Các giá trị thường dùng: DR_20SPS, DR_45SPS, DR_330SPS,...
   * set_pga_gain(uint8_t pgagain): Thiết lập hệ số khuếch đại (PGA). Giúp khuếch đại tín hiệu nhỏ trước khi đo. Các giá trị: PGA_GAIN_1 (mặc định) đến PGA_GAIN_128.
   * select_mux_channels(uint8_t channels_conf): Chọn kênh đầu vào. Có thể cấu hình là:
       * Differential (Vi sai): Đo giữa 2 chân (VD: MUX_AIN0_AIN1).
       * Single-ended (Đơn cực): Đo giữa 1 chân và GND (VD: MUX_SE_CH0).
   * set_conv_mode_single_shot(): Chuyển chip sang chế độ đo một lần (tiết kiệm pin, chỉ đo khi được yêu cầu).
   * set_conv_mode_continuous(): Chuyển chip sang chế độ đo liên tục.

  3. Nhóm đọc dữ liệu
   * Read_Data_Samples(): Đọc dữ liệu thô (24-bit) từ chip. Thường dùng trong chế độ đo liên tục khi chân DRDY báo thấp.
   * Read_SingleShot_SingleEnded_WaitForData(uint8_t channel): Một hàm tiện ích kết hợp: Chọn kênh đơn cực -> Kích hoạt đo -> Đợi dữ liệu sẵn sàng -> Trả về kết quả.
   * Read_SingleShot_Differential_WaitForData(uint8_t channel): Tương tự như trên nhưng dành cho đo vi sai.

  4. Nhóm chức năng nâng cao
   * TemperatureSensorMode_enable(): Kích hoạt cảm biến nhiệt độ nội bộ của chip ADS1220. Khi bật, dữ liệu đọc được sẽ là nhiệt độ chip thay vì điện áp đầu vào.
   * TemperatureSensorMode_disable(): Tắt cảm biến nhiệt độ để quay lại đo điện áp.
   * set_VREF(uint8_t vref_conf): Chọn nguồn điện áp tham chiếu (Nội bộ 2.048V, bên ngoài, hoặc nguồn AVDD).
   * set_pga_bypass(bool pga_bypass): Bật hoặc tắt khối PGA. Khi đo tín hiệu lớn gần bằng nguồn cung cấp, bạn có thể cần bypass PGA.
   * set_IDAC_Current(uint8_t current_conf): Cấu hình dòng điện kích thích (IDAC), thường dùng để đo điện trở hoặc RTD (cảm biến nhiệt độ điện trở).
   * set_IDAC_Routing(uint8_t idac1_routing, uint8_t idac2_routing): Điều hướng dòng IDAC đến các chân đầu vào cụ thể.

  5. Nhóm thao tác thanh ghi trực tiếp (Thường dùng nội bộ)
   * writeRegister(uint8_t address, uint8_t value): Ghi giá trị vào một thanh ghi cụ thể của ADS1220.
   * readRegister(uint8_t address): Đọc giá trị từ một thanh ghi của chip.
   * sendCommands(uint8_t command): Gửi các lệnh điều khiển trực tiếp (như RESET, START).

  Tóm tắt luồng làm việc:
   1. Gọi begin() để khởi động.
   2. Dùng các hàm set_... để cấu hình (tốc độ, độ khuếch đại, kênh).
   3. Nếu dùng chế độ đo 1 lần: Gọi Read_SingleShot_....
   4. Nếu dùng chế độ đo liên tục: Gọi Start_Conv() và sau đó dùng Read_Data_Samples() trong vòng lặp loop().