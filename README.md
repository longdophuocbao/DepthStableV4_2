# DepthStable V4.4 — Thu ngoài đồng và phát lại tại nhà

**Binary theo nhóm tần số** — Dùng [ExperimentCSV.html](simulate/ExperimentCSV.html) đi kèm firmware mới. Trang cũ chỉ hiểu gói đầy đủ và sẽ bỏ sót mẫu. Trang mới đọc được cả luồng V4.4 cũ và mới. Xem [giao thức và kiểm thử](USB_VI.md).

**Điều khiển duy nhất qua USB** — Dùng đúng firmware và ExperimentCSV.html V4.4 phiên bản lệnh 2. ESP khởi động dừng. Không còn task UART2. USB điều khiển và GNSS dùng hai COM riêng.

**Mở simulate/Run_Experiment.cmd**. Windows chạy Python và mở ExperimentCSV.html trên 127.0.0.1:8766. Cần Chrome hoặc Edge, Python 3.10+ và pyserial. Chỉ mở một tab thu. Phiên bản V4.3 dùng giao thức riêng. Không dùng trang hoặc firmware của hai phiên bản lẫn nhau.

**Theo dõi khi ghi.** Dùng đồng bộ firmware, ExperimentCSV.html và Python mới. Bảng ESP hiển thị cực đại và bộ đếm từ khi khởi động. Cảnh báo đỏ báo ghi chậm, mất dữ liệu hoặc ngừng ghi. Giàn có thể vẫn đang chạy khi ghi lỗi. Kiểm tra [các chỉ số chất lượng](USB_VI.md) sau từng lượt.

## Thử trước khi ra đồng

1. Không cắm thiết bị cũng xem được mẫu. [Mở trang](simulate/ExperimentCSV.html), chọn **Phát lại thư mục** rồi chọn [Examples/DEMO_SYNTHETIC](Examples/DEMO_SYNTHETIC). Dữ liệu tổng hợp chỉ để thử đường truyền và giao diện, không dùng làm kết quả nghiên cứu.
2. Trong MATLAB chuyển vào thư mục MATLAB, chạy `verify_demo`. Để xem đồ thị và Scope chạy `R = replay_trial` rồi chọn cùng thư mục. Hàm này nạp dữ liệu cho mô hình AC18_FieldReplay44.slx. Mở trực tiếp file SLX chỉ có dữ liệu khởi tạo. Cần Simulink để chạy mô hình.
3. Nạp đúng firmware qua PlatformIO trong thư mục V4.4. Kiểm tra chiều chuyển động, giới hạn, dừng độc lập, mất liên lạc, lỗi ADC, lệnh USB và thao tác thả nút PWM và reset khi mở COM trong điều kiện thử có kiểm soát trước khi vận hành thực. Không tương tác với laptop trong lúc lái. Dừng ghi không dừng giàn xới. [Xem quyền điều khiển USB](simulate/HUONG_DAN_RTK.md).
4. Ghi thử ít nhất một lượt đủ dài, ví dụ 10 phút. Mở báo cáo Quality và kiểm tra mất mẫu, lỗi CRC, số lần trễ, tình trạng GNSS. Kiểm tra lại tần số thực, nhiệt độ, độ trễ và hiệu năng ghi khi chạy cùng RTK. Không suy ra hiệu năng trên máy từ bài thử giả lập. Chừa dư dung lượng, nên có vài GB mỗi giờ và tắt ngủ tự động trong phiên.

**Lọc chất lượng RTK.** Xem cột fix trong CSV ghép, cùng gnss_valid, gnss_age_ms và rtcm_age_s. [Cách lọc RTK Fixed và cấu hình ZED-F9P](simulate/HUONG_DAN_RTK.md).

## Thu một lượt

- Chọn COM ZED-F9P và xác nhận có vị trí. Bật NTRIP nếu cần. Chờ Fix phù hợp. Kiểm tra cả PVT, RAWX, SFRBX trong lượt thử. Nếu thiếu các bản tin này, cần cấu hình đầu ra của bộ thu trước thí nghiệm. Không có RAWX/SFRBX thì tệp UBX có thể không đủ cho PPK. Cần cả dữ liệu trạm cơ sở phù hợp.
- Kết nối ESP32 ở 460800 baud và đợi gần 100 Hz. Giữ chọn Ghi hai nguồn nếu dùng GNSS. Nếu không có GNSS, bỏ dấu chọn. Python tạo GGA từ NAV-PVT khi cần. Chọn 2 COM khác nhau. Không mở Serial Monitor cùng lúc.
- Nhập độ sâu (5–150 mm). Nhấn **Đặt độ sâu · Auto** khi sẵn sàng cho giàn chuyển động. **Bắt đầu ghi** chỉ mở lượt đo. Có thể ghi trước khi nhấn Auto để thu cả quá trình đáp ứng. Dừng ghi không dừng giàn.
- Tên thư mục trong Trials tự gồm thời gian, AC18, độ sâu nhập lúc mở phiên nếu có (YC, đơn vị mm) và mã riêng. Dùng depth_target và control_state trong CSV để xác định giá trị thực sự được ESP chấp nhận. height_soil_mm là giá trị cấu hình của mô hình, không phải phép đo độ nở đất độc lập.
- Trang tự đánh dấu theo trạng thái trên mẫu ESP. pass_id tăng khi chuyển vào Auto, bằng 0 ngoài Auto. Đổi độ sâu khi vẫn ở Auto có mốc riêng. Một đoạn Auto không nhất thiết là một luống thực tế. Dùng tọa độ GNSS để phân đoạn theo vị trí khi phân tích.
- Nhấn **Dừng ghi**, chờ đóng tệp. Nhấn **Ghi lượt mới** để ghi sang thư mục khác. Không cần nhập lại thông tin ruộng hay mã lượt. Sao lưu nguyên thư mục, không chia sẻ tệp .ntrip.dpapi.
- Nếu tab lỗi, Python giữ các lô đã nhận, đóng sau khoảng 15 giây không có dữ liệu ESP. Mẫu chưa chuyển từ trình duyệt hoặc chưa đồng bộ đĩa có thể mất. Nếu CSV bị cắt, sau khi đã ngừng ghi hãy chạy simulate/Recover_Trial.cmd và chọn thư mục nguồn. Công cụ dựng lại sang thư mục bên cạnh từ ESP.frames, giữ nguyên nguồn. Bản phục hồi không thể tạo lại quan trắc chưa ghi. Dùng báo cáo và bản gốc để đối chiếu.

## Tệp và đồng hồ

| Tệp | Nội dung |
|---|---|
| 01_ESP32_Raw_100Hz.csv | 171 trường thiết bị và trial_id, pass_id, event_id, esp_rx_ms |
| 02_GNSS_Native.csv | Các vị trí GNSS, source là GGA, PVT hoặc PVT+HP theo iTOW |
| 03_ESP32_GNSS_Merged.csv | Mỗi mẫu ESP gắn bản tin nhận trước đó dưới 2 s, kèm gnss_age_ms. Không nội suy |
| 04_Experiment_Events.csv | Mốc tự động theo trạng thái giàn, mẫu ESP và số đoạn Auto |
| 05_Ground_Truth.csv | Các điểm do người dùng nhập. Trống nếu không đo |
| GNSS/receiver.bin, rover.ubx, corrections.rtcm3 | Luồng đầu vào hỗn hợp, các khung UBX hợp lệ, RTCM đã chuyển tới COM |
| ESP.frames | Mỗi bản ghi có 8 byte Unix ms và khung 694 byte |
| Configuration/ | Metadata, hiệu chuẩn, hình học, trạng thái mẫu đầu tiên và cấu trúc gói |
| Firmware/ | Bản sao nguồn từ laptop lúc ghi, không chứng minh firmware thực nạp |
| Quality/acquisition_report.json | Tình trạng đóng phiên, khoảng trống, số gói GNSS, trễ, cờ ADC và lỗi phía trình duyệt |

Dùng timestamp_us của MCU làm trục thời gian. time_s là số giây từ chu kỳ đầu sau khởi động. dt_us là khoảng cách thực, trong khi mô hình firmware vẫn dùng DT = 0,01 s. ESP và GNSS ghép theo đồng hồ nhận Unix trên laptop, không đồng bộ phần cứng PPS. Không coi tọa độ lặp lại mỗi 10 ms là phép đo GNSS mới. Một anten không đo độc lập độ sâu dao hay đầy đủ tư thế. Xem [từ điển các trường](USB_VI.md).

## Replay và phân tích

Ngắt cả hai COM, chọn một thư mục trong ExperimentCSV.html. Phát từ 0,25× đến 10×, tua theo thời gian MCU. Không có lệnh phần cứng trong chế độ phát lại. Bản đồ lưới chạy ngoại tuyến. Lớp nền online là tùy chọn. Khi xem lại thư mục lớn, trình duyệt cần đủ RAM để nạp các kênh hiển thị.

Trong MATLAB, chuyển thư mục hiện hành vào MATLAB của V4.4.

```matlab
R = replay_trial;                       % chọn thư mục, chạy Simulink, vẽ đồ thị
A = check_controller(R.data);           % tính lại từng bước từ trạng thái đã lưu
S = nominal_closed_loop(R.data);        % mô hình danh định tự khép vòng
B = nominal_closed_loop(R.data,struct('Kp',3.0));
```

Không có Simulink thì dùng `R = replay_trial([],true,false)`. R.data chứa toàn bộ bảng, R.seconds là thời gian tương đối. Simulink phát 12 tín hiệu bằng thời điểm MCU thay đổi, gồm độ sâu, góc, PWM sau giới hạn, mode, run, hai công tắc, mặt trượt và dự đoán. Hàm so sánh số liệu mô hình với CSV ở từng mốc.

A tính lại một bước bộ lọc, mô hình độ sâu, Smith và PID–SMC từ trạng thái lưu. Đây là kiểm tra phép tính, không phải chạy kín. S và B dùng mô hình danh định có trễ, góc tấm chắn và đất ghi sẵn. Chỉ mô phỏng đoạn Auto/Manual hợp lệ, tách đoạn khi gặp giới hạn, mất mẫu hoặc đổi mode. Mô hình không tái hiện lực đất, thủy lực thực, địa hình hay sự thay đổi góc tấm chắn do lệnh mới. Không dùng kết quả này làm bằng chứng thực nghiệm của bộ điều khiển khác.
