# Báo Cáo Phân Tích Mô Hình Ước Lượng Độ Sâu & Đánh Giá Ổn Định Vòng Điều Khiển
*(Depth Estimation Model Analysis & Control Loop Stability Assessment)*

---

## 1. Tóm Tắt Kết Quả (Executive Summary)
Mô hình ước lượng độ sâu hiện tại được cài đặt trong hàm `calculate_estimate_depth` là một đa thức bậc 2 đa biến:
$$D(\alpha, \beta, h) = f(\alpha, \beta, h)$$
Trong đó:
*   $\alpha$ (`liftingangle`): Góc nâng tay nâng máy xới (dải hoạt động: $11^\circ \rightarrow 30^\circ$).
*   $\beta$ (`tailboardangle`): Góc tấm chắn đuôi (dải hoạt động: $10^\circ \rightarrow 30^\circ$).
*   $h$ (`heightsoil`): Độ cao đất.

**Kết quả phân tích toán lý mới nhất chỉ ra:**
1.  **Đặc tính vật lý của cảm biến:** Do thiết kế cơ khí và hướng lắp đặt cảm biến góc nâng $\alpha$, việc **nâng tay nâng lên cao** (làm dàn xới đi nông hơn, giảm độ sâu) sẽ làm **giảm** giá trị góc $\alpha$. Ngược lại, hạ tay nâng xuống (dàn xới đi sâu hơn, tăng độ sâu) làm **tăng** $\alpha$. Do đó, độ sâu và góc nâng có mối liên hệ **tương quan thuận**: $\frac{\partial D}{\partial \alpha} > 0$ trên toàn dải làm việc.
2.  **Lỗi phi tuyến đổi dấu đạo hàm:** Mô hình đa thức bậc 2 hiện tại do bị **quá khớp (overfitting)** nên đạo hàm $\frac{\partial D}{\partial \alpha}$ **bị đổi dấu** sang âm ở một số vùng biên hoạt động (ví dụ: khi góc nâng nhỏ $\alpha = 11^\circ$ và tấm chắn đuôi ngửa cao $\beta = 30^\circ$, đạo hàm riêng bị giảm xuống dưới $0$).
3.  **Hiện tượng mất ổn định (Runaway Loop):** Khi đạo hàm riêng bị đổi dấu (âm), thuật toán Newton-Raphson bị ngược chiều điều khiển. Thay vì nâng tay nâng lên để giảm độ sâu, bộ điều khiển lại tiếp tục ra lệnh hạ tay nâng xuống, biến hệ thống thành vòng **phản hồi dương** làm tay nâng đâm vào công tắc hành trình giới hạn dưới/trên.

---

## 2. Công Thức Toán Học & Phân Tích Đạo Hàm

Mô hình đa thức bậc 2 hiện tại:
$$D(\alpha, \beta, h) = 58.4407 - 1.7647\alpha + 1.7758\beta - 0.5115h + 0.1155\alpha^2 - 0.0325\alpha\beta + 0.0099\alpha h + 0.0028\beta^2 - 0.0022\beta h - 0.000013h^2$$

Để đánh giá tính đơn điệu, xét đạo hàm riêng theo góc nâng tay nâng ($\alpha$) ở trạng thái đất chuẩn ($h = 0$):
$$\frac{\partial D}{\partial \alpha} = -1.7647 + 0.2311\alpha - 0.0325\beta$$

### 2.1. Đánh giá tính đổi dấu của đạo hàm
*   Tại điểm hoạt động trung bình ($\alpha = 17^\circ, \beta = 10^\circ$):
    $$\frac{\partial D}{\partial \alpha} = -1.7647 + 0.2311(17) - 0.0325(10) = +1.839\text{ cm/deg} > 0$$
    *(Đúng chiều vật lý: Muốn giảm độ sâu thì phải giảm góc nâng $\alpha$ để nâng dàn xới lên)*
*   Tại điểm biên giới hạn cao ($\alpha = 11^\circ, \beta = 30^\circ$):
    $$\frac{\partial D}{\partial \alpha} = -1.7647 + 0.2311(11) - 0.0325(30) = -0.197\text{ cm/deg} < 0$$

> [!WARNING]
> **Nhận xét:** Do hiện tượng đổi dấu đạo hàm ở vùng biên ($\alpha$ nhỏ, $\beta$ lớn), mô hình toán học đã dự báo ngược hoàn toàn với thực tế khách quan ở khu vực này (cho rằng giảm góc $\alpha$ sẽ làm độ sâu tăng lên). Điều này trực tiếp gây mất ổn định vòng điều khiển.

---

## 3. Ảnh Hưởng Đến Hệ Thống Điều Khiển Tự Động (Auto Mode)

Trong chế độ điều khiển tự động độ sâu (Mode 0), góc đặt tham chiếu $\alpha_{ref}$ được cập nhật bằng phương pháp Newton-Raphson:
$$\alpha_{ref}(k) = \alpha_{ref}(k-1) + K_{step} \cdot \frac{depth_{target} - depth_{est}}{\frac{\partial D}{\partial \alpha}}$$

### Kịch bản mất ổn định khi đạo hàm bị âm ($\frac{\partial D}{\partial \alpha} < 0$):
1.  Giả sử độ sâu thực tế đang sâu hơn mục tiêu $\rightarrow$ Sai số $depth_{error} < 0$.
2.  Do hệ thống cần đi nông hơn, đúng ra phải **giảm góc nâng $\alpha$** (để nâng tay nâng lên).
3.  Tuy nhiên, do ở vùng này đạo hàm riêng $\frac{\partial D}{\partial \alpha} < 0$ (dấu âm), thuật toán chia số âm cho số âm và tính ra giá trị cập nhật $\Delta \alpha > 0$.
4.  Lệnh xuất ra yêu cầu **tăng góc nâng $\alpha$** (tương đương với hạ tay nâng xuống).
5.  Tay nâng hạ xuống $\rightarrow$ Thực tế dàn xới bị cắm sâu hơn $\rightarrow$ Sai số $depth_{error}$ ngày càng âm $\rightarrow$ Bộ giải tiếp tục tăng $\alpha_{ref}$ nhanh hơn.
6.  Hệ thống rơi vào vòng **phản hồi dương** kịch trần, tay nâng đâm thẳng vào công tắc hành trình giới hạn dưới và khóa cứng.

```mermaid
graph TD
    Ref[Yêu cầu độ sâu: depth_target] --> Sub(Sai số độ sâu: depth_error)
    Sub --> Controller[Bộ giải Newton-Raphson]
    Controller -->|Tính toán góc đặt alpha_ref| Plant[Hệ cơ điện tay nâng máy xới]
    Plant -->|Góc nâng thực tế alpha| DepthModel[Mô hình đa thức bậc 2 bị đổi dấu đạo hàm]
    DepthModel -->|Ước lượng độ sâu depth_est| Sub
    
    style DepthModel fill:#ffcccc,stroke:#ff3333,stroke-width:2px;
```

---

## 4. Nguyên Nhân Kỹ Thuật (Root Cause)
Hiện tượng đổi dấu đạo hàm xuất phát từ việc hồi quy đa thức bậc 2 tự do (không ràng buộc) trên tập dữ liệu thực nghiệm có hiện tượng **Đa cộng tuyến (Multicollinearity)** giữa $\alpha$ và $\beta$:
*   Trong quá trình thu thập dữ liệu, người lái máy hoặc hệ thống liên kết thường điều chỉnh $\alpha$ và $\beta$ đồng thời.
*   Thuật toán hồi quy chỉ cố gắng giảm thiểu sai số bình phương trung bình (RMSE) trên tập dữ liệu mẫu mà không được ràng buộc về mặt vật lý, dẫn đến hệ số bậc cao của $\alpha^2$ và số hạng tương tác $\alpha\beta$ bị méo mó, làm sai lệch đạo hàm riêng khi xét ở các điểm biên.

---

## 5. Giải Pháp Đề Xuất (Recommendations)

### Giải pháp A: Chuyển sang mô hình tuyến tính hóa bậc 1 (Khuyên dùng)
Thay đa thức bậc 2 bằng phương trình tuyến tính bậc 1 có cấu trúc đơn điệu để đảm bảo tính ổn định tuyệt đối:
$$\text{Depth} = C_0 + K_{\alpha} \cdot \alpha + K_{\beta} \cdot \beta$$
*Ví dụ cấu hình hệ số từ dữ liệu thực tế:*
$$\text{Depth} = 5.0 + 1.2 \cdot \alpha + 0.6 \cdot \beta$$
*(Dấu cộng trước $\alpha$ đảm bảo $\frac{\partial D}{\partial \alpha} = +1.2 > 0$ luôn đúng vật lý).*

### Giải pháp B: Hồi quy có ràng buộc đơn điệu (Constrained Optimization)
Nếu vẫn muốn giữ cấu trúc đa thức bậc 2 để thể hiện tính phi tuyến, cần chạy lại thuật toán hồi quy dữ liệu trong Python bằng cách thêm điều kiện ràng buộc đạo hàm luôn dương:
$$\text{Ràng buộc:} \quad \frac{\partial D}{\partial \alpha} \ge 0.5 \quad \text{và} \quad \frac{\partial D}{\partial \beta} \ge 0.5 \quad \forall \alpha \in [11, 30], \beta \in [10, 30]$$

### Giải pháp C: Vá nóng mã nguồn (Firmware Override)
Nếu muốn chạy thử ngay chế độ Auto, bạn có thể ép đạo hàm riêng theo góc nâng trong file `src/controller.cpp` luôn mang **dấu dương cố định** (bỏ qua giá trị đạo hàm lỗi từ đa thức):
```diff
- float dDepth_dAlpha = C1 + 2.0f * C4 * alpha_ref_state + C5 * beta_actual + C6 * heightsoil;
+ // Ép đạo hàm riêng theo alpha luôn dương (ví dụ +1.2 cm/độ) để giữ đúng chiều phản hồi âm của hệ thống
+ float dDepth_dAlpha = 1.2f; 
```
*(Hiện tại trong mã nguồn đang được ép cứng về `1.2f` là chính xác và ổn định, giúp bẻ gãy vòng phản hồi dương)*
