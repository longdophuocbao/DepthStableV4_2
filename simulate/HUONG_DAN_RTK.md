# V4.4 — Điều khiển và hiệu chỉnh RTK

[Xem quy trình ghi và phục hồi dữ liệu](../README.md). Mở Run_Experiment.cmd để chạy Python trên 127.0.0.1:8766. NTRIP dùng tài khoản Windows DPAPI đã có, nhập lại bằng python ntrip_credentials.py nếu đổi tài khoản máy tính. Dịch vụ TCP NTRIP v1 không mã hóa, gửi tài khoản và vị trí GGA tới caster khi bạn xác nhận. Đóng NTRIP khi xong. Chỉ bật lớp bản đồ online nếu chấp nhận gửi yêu cầu ô bản đồ.

Bộ thu cần phát GGA và nhận RTCM3 trên đúng cổng. NAV-PVT bổ sung vận tốc và độ chính xác ước tính. Chương trình không tự cấu hình bộ thu. Kiểm tra RAWX và SFRBX nếu cần quan trắc thô. RTK Fixed là fix 4, Float là 5. Số byte RTCM không đảm bảo nghiệm Fixed.

## Đặt độ sâu và nâng Home bằng laptop

Cần nạp firmware mới trong DepthStableV4_4 qua PlatformIO. Không mở Serial Monitor cùng lúc. Chỉ sử dụng cùng firmware V4.4. Không điều khiển khi lái xe. Trước lần thử đầu tiên, cố định máy và cô lập truyền động để kiểm tra tín hiệu, chiều, công tắc, mất liên lạc và dừng độc lập. Dừng trên web chỉ là lệnh phần mềm.

1. Kết nối ESP ở 921600 baud. Giàn dừng khi khởi động. Chờ “Sẵn sàng · Đã dừng”. Không cần chuyển quyền. Nếu vẫn chờ phản hồi, kiểm tra đúng phiên bản firmware và trang web.
2. Độ sâu Auto từ 5 đến 150 mm nguyên. Góc nâng Manual từ 0 đến 35 độ, bước 0,1 độ. Nhấn lệnh và xác nhận trong 6 giây.
3. Home giữ đúng chiều PWM dương của cơ cấu cũ, dừng tại công tắc trên GPIO 33 hoặc hết 15 giây. Sau khi tới trên, Auto hoặc Manual có thể hạ giàn trở lại.
4. Thử PWM trực tiếp khi đang dừng. Nhập số nguyên có dấu từ −150 đến 150, khác 0. Giữ nút bằng chuột hoặc cảm ứng. Thả nút, mất tiêu điểm hoặc chạm giới hạn theo hướng chạy sẽ yêu cầu dừng. Không dùng PWM để giữ vị trí.
5. Chiều cao đất 0–50 mm, bước 0,1 mm. Chỉ lưu lúc dừng. Kiểm tra giá trị “Đất” đọc lại từ mẫu MCU. Lưu vào cùng vùng nhớ depth-soil như trước, dùng lại sau khởi động. Mục đất nở trong thông tin lượt là ghi chú đo thực địa, không thay đổi bộ điều khiển.
6. Nút DỪNG GIÀN hoặc Esc hủy lệnh chuyển động. Mất nhịp USB 500 ms, quá hạn Home, lỗi ADC hoặc hai giới hạn cùng tác động sẽ dừng ở chu kỳ kiểm tra tiếp theo. Sau khi xử lý nguyên nhân, chọn Đặt lại sau dừng và xác nhận để về trạng thái sẵn sàng. Cần lệnh mới để chạy. Dừng ghi CSV không dừng giàn.
7. Khi replay, cổng điều khiển bị khóa. Trong CSV, control_source luôn là 1 khi chạy bản này. Các lượt cũ có thể có giá trị 0. Đọc run_state cùng mode và control_state.
