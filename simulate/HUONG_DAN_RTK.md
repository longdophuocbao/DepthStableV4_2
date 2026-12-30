# V4.4 — Điều khiển và hiệu chỉnh RTK

[Xem quy trình ghi và phục hồi dữ liệu](../README.md). Mở Run_Experiment.cmd để chạy Python trên 127.0.0.1:8766. NTRIP dùng tài khoản Windows DPAPI đã có, nhập lại bằng python ntrip_credentials.py nếu đổi tài khoản máy tính. Dịch vụ TCP NTRIP v1 không mã hóa, gửi tài khoản và vị trí GGA tới caster khi bạn xác nhận. Đóng NTRIP khi xong. Chỉ bật lớp bản đồ online nếu chấp nhận gửi yêu cầu ô bản đồ.

## Thu vị trí và kiểm tra chất lượng

1. Chạy lại Run_Experiment.cmd sau khi cập nhật Python và mở lại trang. Khi chỉ có một thiết bị USB u-blox 1546:01A9, trang tự chọn cổng đó. Kiểm tra cổng, bấm **Kết nối ZED** và kiểm tra vị trí. Không mở u-center cùng lúc.
2. Chọn **Bật NTRIP** khi có GGA sẵn sàng. Python có thể tạo GGA từ NAV-PVT hợp lệ, dùng tọa độ HPPOSLLH cùng iTOW nếu có. GGA tạo ra chỉ dùng để gửi đến caster, không ghi trùng vào CSV. Bản tin PVT không có HP vẫn được ghi. Khi còn kết nối, kiểm tra số byte RTCM tăng và trạng thái Fixed. Sau khi đã nhận RTCM, nếu 6 giây không có khung hợp lệ, trình đọc sẽ đóng phiên và thử kết nối lại sau 5 giây.
3. Kiểm tra **Ghi hai nguồn**, sau đó bắt đầu ghi. Đọc chất lượng từng hàng trong 03_ESP32_GNSS_Merged.csv. Cột fix ghi 4 cho RTK Fixed, 5 cho RTK Float, 2 cho DGPS, 1 cho GNSS, 0 cho không có nghiệm. Ô trống là không có vị trí ghép tương ứng. gnss_valid chỉ báo có nghiệm hợp lệ. Kiểm tra thêm gnss_hacc_mm và gnss_vacc_mm (ước lượng của bộ thu), gnss_age_ms (tuổi bản tin lúc ghép) và rtcm_age_s (thời gian từ khi Python chuyển khung RTCM hợp lệ gần nhất). Trạng thái Fixed có thể còn được báo khi hiệu chỉnh đã gián đoạn.
4. Báo cáo Quality/acquisition_report.json có merged_fix_histogram theo hàng ESP và hai số đếm lọc Fixed. Ngưỡng gợi ý 250 ms cho tuổi GNSS, 3 s cho RTCM. Các ngưỡng này chỉ dùng để rà soát, không xóa hàng nào. Nếu chỉ phân tích điều khiển, giữ nguyên các mẫu ESP kể cả khi vị trí kém. Để đếm vị trí riêng biệt dùng gnss_id hoặc gnss_itow_ms, không đếm số hàng ESP.

Ví dụ lọc trong MATLAB khi đã nạp bảng T từ tệp ghép. Nếu toàn bộ cột tuổi trống, không có đủ bằng chứng để xếp vào nhóm này.

~~~matlab
keep = T.fix == 4 & T.gnss_valid == 1 & T.gnss_age_ms >= 0 & T.gnss_age_ms <= 250 ...
    & T.rtcm_age_s >= 0 & T.rtcm_age_s <= 3;
T_fixed = T(keep,:);
~~~

## Cấu hình ZED-F9P

Cấu hình thử trên HPG 1.51 với phép đo 100 ms, NAV mỗi 2 phép đo (5 Hz), PVT và HPPOSLLH mỗi nghiệm, DOP 1 Hz, RAWX 10 Hz và SFRBX theo dữ liệu vệ tinh. ESP vẫn chạy 100 Hz. Tần số NAV ảnh hưởng cả đầu ra định vị khác của bộ thu. Tốc độ 460800 trên trang không thay đổi baud UART của ZED.

Công cụ riêng trong thư mục simulate. Đóng cổng trong ứng dụng trước khi chạy. Thay COM4 bằng cổng thực. Không cần chạy lại nếu máy đã có cấu hình này.

- python zed_config.py COM4 để chỉ đọc thông số.
- python zed_config.py COM4 --apply để lưu các khóa thay đổi vào Trials/ReceiverBackup rồi áp dụng và đọc lại RAM, BBR, Flash. Giữ cấu hình PVT, HP và RTCM đầu vào có sẵn.
- python zed_config.py COM4 --restore <đường_dẫn_json> để khôi phục các khóa được sao lưu. Nếu đã thay đổi qua nhiều bước, khôi phục theo thứ tự mới nhất đến cũ nhất.

Quan trắc RAWX và SFRBX được giữ trong GNSS/rover.ubx. Cần dữ liệu trạm tham chiếu phù hợp để xử lý PPK.

## Đặt độ sâu và nâng Home bằng laptop

Cần nạp firmware mới trong DepthStableV4_4 qua PlatformIO. Không mở Serial Monitor cùng lúc. Chỉ sử dụng cùng firmware V4.4. Không điều khiển khi lái xe. Trước lần thử đầu tiên, cố định máy và cô lập truyền động để kiểm tra tín hiệu, chiều, công tắc, mất liên lạc và dừng độc lập. Dừng trên web chỉ là lệnh phần mềm.

1. Kết nối ESP ở 460800 baud. Giàn dừng khi khởi động. Chờ “Sẵn sàng · Đã dừng”. Không cần chuyển quyền. Nếu vẫn chờ phản hồi, kiểm tra đúng phiên bản firmware và trang web.
2. Độ sâu Auto từ 5 đến 150 mm nguyên. Góc nâng Manual từ 0 đến 35 độ, bước 0,1 độ. Lệnh được gửi ngay khi nhấn nút.
3. Home giữ đúng chiều PWM dương của cơ cấu cũ, dừng tại công tắc trên GPIO 33 hoặc hết 15 giây. Sau khi tới trên, Auto hoặc Manual có thể hạ giàn trở lại.
4. Thử PWM trực tiếp khi đang dừng. Nhấn giữ **Hạ · −100** hoặc **Nâng · +100** bằng chuột hoặc cảm ứng. Thả nút bình thường gửi RELEASE_PWM (10), dừng và trở về sẵn sàng. Mất tiêu điểm khi giữ, hủy thao tác hoặc chạm giới hạn theo hướng chạy sẽ dừng và khóa. Cần cập nhật cả firmware và giao diện. Không dùng PWM để giữ vị trí.
5. Độ nở đất (0–50 mm, bước 0,1 mm) nằm cạnh độ sâu đặt. ESP dùng giá trị này để tính độ sâu ước lượng và lưu giá trị qua lần khởi động sau. Khi giàn đã dừng và sẵn sàng, sửa rồi nhấn **Lưu độ nở**. Auto chỉ khả dụng khi giá trị trên mẫu ESP khớp với ô nhập. Nếu không đổi, không cần nhập lại.
6. Nút DỪNG GIÀN hoặc Esc hủy lệnh chuyển động. Mất nhịp USB 500 ms, quá hạn Home, lỗi ADC hoặc hai giới hạn cùng tác động sẽ dừng ở chu kỳ kiểm tra tiếp theo. Sau khi xử lý nguyên nhân, chọn Mở khóa điều khiển để về trạng thái sẵn sàng. Cần lệnh mới để chạy. Dừng ghi CSV không dừng giàn.
7. Khi replay, cổng điều khiển bị khóa. Trong CSV, control_source luôn là 1 khi chạy bản này. Các lượt cũ có thể có giá trị 0. Đọc run_state cùng mode và control_state.
