# Giao thức đo V4.4

USB 460800 8N1. Gói đồng bộ đầy đủ 694 byte gồm AA 64, độ dài payload 688 little-endian, 688 byte dữ liệu và CRC16-CCITT (0xffff, polynomial 0x1021) của payload. Khung trạng thái AD 53 độc lập. Dùng [schema.json](simulate/schema.json) để biết thứ tự trường và định dạng struct Python. Gói điều khiển và phản hồi dùng phiên bản 2. Chỉ dùng USB 460800 baud. MonitorControl.html cũ chỉ dùng với giao thức V4.3. Trang thu V4.4 là ExperimentCSV.html.

## Truyền 100 Hz

Mỗi mẫu dùng một gói. Chỉ tác vụ USB TX đóng gói. Trang web phục hồi đúng 688 byte trước khi chuyển cho Python. Không làm tròn float32 hoặc nội suy. Các trường thay đổi ở giữa hai mốc làm mới được gửi ngay.

| Gói | Thời điểm | Nội dung |
|---|---|---|
| AA 64 | Đầu luồng, mỗi 100 mẫu, đổi cấu hình, cạnh lên reset, gián đoạn ID, sau lỗi TX hoặc khi gói rút gọn quá lớn | Toàn bộ mẫu, cả cấu hình và lịch sử 64 phần tử |
| AA 66 | Mỗi 10 mẫu nếu chưa gửi AA 64 | Làm mới trạng thái và chẩn đoán. Từ ngoài cấu hình không có trong mặt nạ được đặt về 0 |
| AA 67 | Khi trạng thái, lệnh hoặc giới hạn thay đổi giữa các mốc trên | Nhóm sự kiện và các từ thay đổi |
| AA 65 | Các chu kỳ còn lại | ID và các từ thay đổi |

AA 65–67 dùng 2 byte nhận dạng, 2 byte độ dài thân, thân và CRC16 của cả tiêu đề lẫn thân. Thân gồm mặt nạ 22 byte, N từ 4 byte theo thứ tự tăng dần và CRC16 của mẫu đã phục hồi. Tổng cộng 30 + 4N byte. Tất cả theo little-endian. Bit k%8 của byte k/8 trong mặt nạ ứng với từ k trong 172 từ, tính từ 0. timestamp_us chiếm hai từ. Xem src/field_wire.h và expandWire() trong ExperimentCSV.html.

Gói thường kế thừa các từ vắng mặt từ mẫu hợp lệ trước đó. Thay đổi được gửi lặp ở mẫu kế tiếp để chịu mất một gói. Khi mất nhiều gói, trang bỏ qua mẫu không thể xác minh cho đến mốc làm mới phù hợp. Nếu mất cả thay đổi cấu hình thì có thể cần chờ AA 64 tiếp theo. Kết nối giữa lượt cũng cần chờ AA 64, bình thường tối đa khoảng 1 giây. Không tạo mẫu thay thế. Kiểm tra khoảng trống sample_id và usb_drop_count sau mỗi lượt.

ESP.frames giữ 8 byte thời gian nhận và 694 byte AA 64 cho mỗi mẫu hợp lệ. CSV ghép giữ 204 cột. Replay web và MATLAB/Simulink dùng dữ liệu đã phục hồi. Chỉ báo USB RX trên trang tính từ số byte nhận trong mỗi khoảng cập nhật, kể cả trạng thái giàn.

## Giám sát chu kỳ và ghi dữ liệu

Core 0 quản lý trạng thái giàn. Core 1 chỉ sao chép trạng thái 14 byte và trao đổi yêu cầu/kết quả ghi chiều cao đất qua vùng nhớ được khóa trong lúc sao chép. Không giữ khóa khi truyền USB hoặc ghi flash. Vòng điều khiển vẫn chạy theo chu kỳ danh định 10 ms. Hai kênh ADS1220 dùng chung thời hạn chờ 8 ms từ đầu chu kỳ. Nếu quá hạn, cờ sensor_status được đặt và cơ chế dừng lỗi cảm biến hiện có được áp dụng khi đang chạy. Đây là giới hạn chờ phần mềm, có thể bị vượt khi CPU bị ngắt hoặc SPI chậm.

Gói AD 54 có 32 byte. Sau hai byte đầu là bảy uint32 little-endian, lần lượt là số chu kỳ trễ so với lịch, sai lệch chu kỳ tối đa (µs), thời gian thực thi tối đa (µs), số chu kỳ quá hạn ADC, mức hàng đợi mẫu cao nhất, số mẫu bỏ ở queue và số lỗi TX. Hai byte cuối là CRC16 của 30 byte đầu. Đây là bộ đếm và cực đại từ lúc khởi động. Cứ 100 chu kỳ sẽ có một bản cập nhật, có thể bỏ qua khi TX bận. Dữ liệu này nằm trong browser.timingStart và browser.timingEnd nếu đã nhận được, không thêm cột CSV.

Trong Quality/acquisition_report.json, abs_period_error_us tính cho các cặp ID liền nhau. usb_drop_delta lấy từ chênh lệch bộ đếm ở đầu và cuối lượt. pvt_missing_estimate dựa trên khoảng iTOW xuất hiện nhiều nhất, có thể sai nếu đổi tốc độ GNSS hoặc mất dữ liệu đều đặn. Kiểm tra thêm tệp gốc nếu dùng cho bài báo.

Web Worker giải mã Binary. Heartbeat, STOP và Web Serial vẫn thuộc trang chính. Khi trình duyệt bị ẩn, mất kết nối hoặc quá thời hạn, cơ chế dừng hiện hành vẫn áp dụng. Trang đệm tối đa 100 lô gửi (10 mẫu/lô, khoảng 10 giây), cảnh báo từ 20 lô. Python đệm riêng 32.768 mục GNSS gồm dữ liệu thô, UBX, bản ghi vị trí và RTCM. gnss_queue_rejected đếm mục bị từ chối khi đầy, không phải số epoch. Khi dừng ghi bình thường, dữ liệu còn trong hàng đợi được xử lý trước khi đóng tệp. Dữ liệu trong RAM vẫn có thể mất khi mất điện. Cảnh báo ghi không thay thế lệnh STOP.

## Kiểm thử trên máy tính

Biên dịch test/field_encoder.cpp với C++14 thành .pio/encode.exe, chạy `node test/experiment.cjs .pio/encode.exe` rồi `python test/test_field.py`. Chạy Node không có tham số để kiểm tra luồng AA 64 cũ. Dùng node test/worker.cjs để thử mã Worker trong luồng riêng và python test/test_buffered.py để thử khi khóa ghi đĩa bị giữ, tràn hàng đợi hoặc thiếu epoch PVT.

Với 1.200 mẫu demo, trung bình 117,70 byte/mẫu. Với bộ thử biến thiên mạnh trong test/wire.cjs, trung bình 291,41 byte/mẫu. Tính thêm 20 gói trạng thái 14 byte và một gói chẩn đoán 32 byte mỗi giây, tải lần lượt là 26,22% và 63,92% ở 460800 baud. Mỗi giây có thể truyền 46.080 byte với 8N1. Nếu gửi liên tục 100 gói đầy đủ mỗi giây cùng trạng thái, cần 69.712 byte/s, vượt khả năng đường truyền. Theo dõi USB RX, khoảng trống sample_id và usb_drop_count khi chạy thử ngoài đồng.

| Trường | Quy ước |
|---|---|
| sample_id, timestamp_us, dt_us | Chu kỳ từ khởi động, đồng hồ đơn điệu µs, khoảng cách chu kỳ. Khoảng trống ID không xác định riêng nguyên nhân mất mẫu |
| execution_us, deadline_miss | Thời gian trước khi đưa mẫu vào queue, cờ từ 10000 µs trở lên. Không gồm toàn bộ chi phí lập lịch và TX |
| usb_drop_count | Tổng tích lũy số mẫu bỏ ở queue và TX trên ESP tại đầu chu kỳ. Khác mất mẫu sau UART |
| adc_ch0_raw, adc_ch1_raw | Số đếm trả về từ ADS1220 trước đảo chiều, hiệu chuẩn, giới hạn góc |
| adc_ch0_valid, adc_ch1_valid | Kiểm tra miền mở 0…8388607. Thư viện trả 0 khi timeout nên không tách được mọi nguyên nhân lỗi |
| sensor_status | Bit 0 lỗi miền CH0, bit 1 CH1, bit 2 sensorOk sai (gồm thời gian đọc) |
| adc_offset_ch0/1 | count. lift_offset và tail_offset là góc hiệu chỉnh người dùng, độ |
| lift_raw, tail_raw | Góc sau hiệu chuẩn và giới hạn, trước lọc, độ. lift_filt và tail_filt là góc đã lọc |
| est_depth, depth_target, depth_error, height_soil_mm | mm. Sai số bằng đặt trừ ước lượng. height_soil_mm là tham số MCU, không phải chiều cao đất đo độc lập |
| mode, run_state | 0 Auto, 1 Manual, 2 Home, 3 Direct PWM. Đọc cùng run_state. Có thể mode 1 khi dừng |
| control_source, control_state | 1 USB. State 1 Idle, 2 Auto, 3 Home, 4 chạm trên, 5 Halted, 6 Manual, 7 Direct PWM, 8 lưu chiều cao đất |
| stop_reason | 0 bình thường, 1 yêu cầu dừng hoặc giới hạn PWM, 2 liên lạc/khóa, 3 quá hạn Home, 4 lỗi lưu đất, 5 hai giới hạn, 6 ADC |
| limit_fwd, limit_rev, home_reached | Công tắc GPIO 33 và 32 tác động HIGH. home_reached có thể được giữ sau khi về gốc |
| u, u_eq, u_sw, u_sw_i, u_direct | Thang 255. u trong Auto là lệnh trước giới hạn phần cứng, u_sw_i là trạng thái tích phân STA nhân 255 |
| u_unsat, u_normalized, u_hardware, u_applied | Tổng eq + sw sau giới hạn từng thành phần, lệnh chọn theo mode, sau giới hạn ±0,95, sau bảo vệ. Lệnh duty có dấu, không phải điện áp đo |
| pwm_in1, pwm_in2 | Duty yêu cầu 0…1. Không đo trực tiếp tại chân |
| saturation_flag | Bit 0 tổng vượt ±1, bit 1 giới hạn phần cứng, bit 2 lệnh áp dụng khác yêu cầu |
| motor_pulse_interval_us, motor_pulse_age_us | Khoảng cách xung GPIO 13, tuổi xung µs. 4294967295 nếu chưa có xung. Không suy ra tốc độ PTO khi chưa xác minh tỷ số truyền |
| sp_raw, sp_ref, dot_alpha_ref, ddot_alpha_ref | Góc trước/sau lọc tham chiếu, tốc độ và gia tốc. Đơn vị độ, độ/s, độ/s² |
| dot_alpha_raw, dot_alpha_filtered, de_raw | Đạo hàm góc dự đoán trước/sau lọc, đạo hàm sai số thô. Độ/s |
| y_model_nd/wd, v_model_nd/wd, y_pred | Góc và vận tốc mô hình không trễ/có trễ sau bước tính, dự đoán Smith |
| pre_*, ref_x1, ref_x2, u_prev, delay_0…63 | Trạng thái trước bước, kể cả khi bắt đầu ghi giữa luống. history_index bắt đầu từ 0. delay_steps là số phần tử có hiệu lực. u_prev theo đúng biến firmware, có thể khác PWM thực sự sau bảo vệ |
| controller_reset, model_reset | Reset trạng thái điều khiển theo chuyển mode/run, và reset hoặc khởi tạo lại mô hình |
| sp_amp, sp_freq | Dự phòng, giá trị 0, không có kích thích thử tương ứng |
| esp_rx_ms, gnss_rx_ms, gnss_age_ms | Unix ms tại laptop và chênh lệch hai thời điểm nhận. Cách ghép dùng giá trị gần nhất trong quá khứ dưới 2 giây, không đồng bộ PPS |
| gnss_itow_ms, gnss_utc_date, utc_hhmmss | Tuần GNSS tính bằng ms từ đầu tuần, ngày UTC và giờ UTC nếu có. Giữ giờ dạng văn bản |
| fix, gnss_valid, source | 0 không nghiệm, 1 GNSS, 2 DGPS, 4 Fixed, 5 Float. valid không đảm bảo Fixed. PVT+HP ghép NAV-PVT và HPPOSLLH cùng iTOW. GGA tạo cho caster không nhân đôi số hàng |
| lat_deg, lon_deg, altitude_msl_m, geoid_m, ellipsoid_m | Độ thập phân và các cao độ anten tính bằng m |
| gnss_hacc_mm, gnss_vacc_mm, hdop, pdop | Ước tính độ chính xác của receiver và hệ số hình học, không phải sai số kiểm chứng thực địa |
| vel_n_mps, vel_e_mps, vel_d_mps, ground_speed_mps | Vận tốc Bắc, Đông, hướng xuống, mặt đất, m/s |
| heading_motion_deg, speed_accuracy_mps, heading_accuracy_deg | Hướng chuyển động và độ chính xác ước lượng. Không dùng làm góc tư thế của giàn |
| correction_age_s, rtcm_age_s, rtcm_bytes | Tuổi hiệu chỉnh GGA, tuổi khung RTCM được chuyển tới cổng receiver, số byte tích lũy |
