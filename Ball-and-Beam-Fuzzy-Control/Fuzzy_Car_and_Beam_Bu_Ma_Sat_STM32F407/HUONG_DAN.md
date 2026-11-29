# Bù ma sát nghỉ cho Car and Beam

Log ở mode `P` cho thấy `r_mm=167`, `x_mm=154`, vận tốc quanh 0 và `pwm_us=1428–1429`. Theo hiệu chuẩn 1470 µs ngang và 1060 µs tại −35°, lệnh này tương ứng khoảng −3,5 đến −3,6° tay servo. [Suy luận] Hiện tượng phù hợp với ma sát nghỉ hoặc cản cơ khí ở vị trí đó. Kiểm tra ngưỡng bằng xung lúc xe thực sự bắt đầu lăn.

Áp một góc lớn cho đến khi hai giá trị vị trí hiển thị bằng nhau dễ gây vọt lố. Xe đã có vận tốc khi đọc được mẫu qua đích, và servo cần thời gian để đổi góc. Khi phản hồi đổi dấu, cùng luật có thể kéo xe quay ngược và tạo dao động lặp. [Olsson và Åström, Friction Generated Limit Cycles](https://lucris.lub.lu.se/ws/portalfiles/portal/4772595/625711.pdf)

## Bộ điều khiển triển khai

Vòng điều khiển dùng FIS Sugeno đã có để tính góc danh định. Bộ bù ma sát trong `beam_stiction.h` xử lý riêng giai đoạn đứng yên gần đích. Nó dùng ngưỡng góc tay servo từ phép đo hai chiều, dò tăng từng 1,5° tối đa thêm 3° khi chưa phát hiện chuyển động, và xóa phần tăng khi đổi mục tiêu hoặc vào F lại. Lệnh `P` dùng bộ PD gốc để so sánh.

| `stc` | Chương trình đang làm gì |
|---|---|
| `T` | Theo lệnh fuzzy danh định. |
| `W` | Kiểm tra xe gần như đứng yên trong 350 ms, trong phạm vi hiệu chỉnh 45 mm tính từ đích và cách hai đầu ray ít nhất 20 mm. |
| `B` | Tăng góc tới ngưỡng bắt đầu lăn theo chiều cần đi, cộng biên ban đầu 1,2° và kẹp ở góc đã hiệu chuẩn. |
| `R` | Ngắt bù khi phát hiện xe lăn, vào vùng đích, đổi dấu sai số hoặc hết thời gian thử. Hạ góc nhanh và phanh theo vận tốc trong chiều vừa bù. |
| `H` | Khi xe gần đứng yên và sai số đo không quá 4 mm, đưa thanh về ngang. Rời vùng giữ khi sai số lớn hơn 7 mm. |
| `L` | Về ngang khi ngưỡng chạm biên, hết số lượt hoặc hết khoảng tăng cho phép. Đặt mục tiêu mới hoặc gửi `S` rồi `F` để bắt đầu lượt khác sau khi kiểm tra. |
| `-` | Fuzzy danh định với các ngưỡng bù đặt bằng 0. |

Thời gian bù tối đa mỗi lượt là 1,4 s và tối đa 4 lượt theo cùng điểm đặt. Giai đoạn phanh giảm độ trễ nhả góc bằng giới hạn tốc độ riêng `BB_STICTION_RELEASE_RAD_S`. Độ lớn góc phanh còn được giới hạn theo ngưỡng lăn chiều ngược. Trong bản mô phỏng, lệnh tăng góc danh định dùng `0.87 rad/s`. Khi thoát bù, giới hạn lệnh là `7.5 rad/s`, còn mô hình servo có quán tính và giới hạn riêng. Mất echo vẫn đưa servo về ngang ngay, hai mẫu lỗi liên tiếp chuyển về manual.

## Lắp vào Keil

1. Chép `Core/Src/ball_beam.c` và `Core/Inc/beam_stiction.h` của gói vào hai thư mục tương ứng trong project STM32. `beam_fis_table.h` đi kèm là bảng FIS Car and Beam đã dùng để chạy mô phỏng. Nếu project đang có bảng tra phù hợp, dùng bảng của project.
2. Dùng `beam_config.h` đã hiệu chuẩn trên xe. Thêm các dòng sau trước `#endif`. Hai góc 20° và 24° dưới đây là **ví dụ mô phỏng**, thay bằng ngưỡng đo ở từng chiều trên xe.

```c
#define BB_STICTION_NEG_DEG      20.0f  /* huong tang x, xe di ve B */
#define BB_STICTION_POS_DEG      24.0f  /* huong giam x, xe di ve A */
#define BB_STICTION_MARGIN_DEG   1.2f
#define BB_STICTION_IN_MM        4.0f
#define BB_STICTION_OUT_MM       7.0f
```

Giá trị `0.0f` tắt bù ở chiều tương ứng. Giữ hai cặp góc/xung hiệu chuẩn servo theo kết quả đo của xe. Các số khác có mặc định trong `beam_stiction.h` và có thể ghi đè ở `beam_config.h`. Bản giả lập dùng `BB_KP=5.0f`, `BB_KD=0.4f` để tái tạo trường hợp PD trong log, cùng `BB_DIRECT_RAD_SCALE=-0.1745329252f` cho Fuzzy danh định.

3. Gửi `N` để đưa thanh về ngang. Đặt xe đứng gần vùng cần hiệu chỉnh. Trong manual, dùng `−` hoặc `+` để tăng độ nghiêng từng bước và ghi `pwm_us` đầu tiên làm xe tự lăn. Đo lại vài lượt cho hai chiều. Với hiệu chuẩn 1470/1060/1920 µs và biên ±35°, đổi xung lăn sang độ lớn góc tay servo bằng
   $$
   \theta_{s,-}=35\frac{1470-p_-}{410},\qquad
   \theta_{s,+}=35\frac{p_+-1470}{450}.
   $$
   Chiều tăng x ứng với p nhỏ hơn 1470 µs. Nếu ngưỡng dao động theo vị trí hoặc cần tới sát 35°, kiểm tra bánh cạ ray và độ ổn định của ngưỡng trước khi tăng góc bù.
4. Rebuild và nạp. Thử từ trạng thái đứng yên với sai số khoảng 10–15 mm, có chặn mềm ở hai đầu. Gửi `S`, chọn `3` hoặc `R<mm>;`, chờ `ok=1` và gửi `F`. Log `STICTION ON` xác nhận đã nhập ngưỡng. Bật tạm `BB_LOG_PERIOD_MS=70U` trong `beam_config.h` nếu muốn thấy từng pha. Đọc `stc`, `try`, `theta_req_mdeg`, `theta_cmd_mdeg` và `pwm_us`. `theta_req_mdeg` là góc danh định từ FIS, còn `theta_cmd_mdeg` là góc lệnh đã qua bù và giới hạn. Chia góc log cho 1000 ra độ. `S` đưa thanh về ngang ngay, xe đang lăn vẫn có thể trôi theo quán tính.

## Kiểm thử và mô phỏng

Mã C chạy trong vòng lặp mô phỏng qua HAL giả lập. Mô hình dùng góc ray gần đúng $\alpha=(0.081/0.26)\theta$, servo bậc nhất có giới hạn tốc độ, lượng tử echo A/B và bộ lọc vận tốc thực tế trong firmware. Xe đứng khi gia tốc do trọng lực dọc ray còn dưới ngưỡng ma sát nghỉ. Khi lăn, mô hình dùng ma sát Coulomb động và cản nhớt. Ngưỡng danh định 20°/24°, tỷ lệ ma sát động 0,55, hằng số servo 80 ms và nhiễu vị trí 0,25 mm RMS là giả thiết. Bước tích phân là 2 ms. Vòng điều khiển chạy 70 ms trong ca chuẩn. Tra cứu các tham số riêng của từng ca trong CSV. [Canudas de Wit và cộng sự, A New Model for Control of Systems with Friction](https://lup.lub.lu.se/search/ws/files/6363840/8498924.pdf)

Thời gian xác lập là lúc sai số thực trong mô hình nằm trong ±5 mm và vận tốc dưới 10 mm/s theo trị tuyệt đối cho tới hết lượt thử 10 s, với ít nhất 1 s quan sát trong vùng. Vượt miền 0–250 mm được tính là thất bại.

| Phương án | 14 ca định sẵn | 64 ca quét tham số |
|---|---:|---:|
| PD | 1/14 | 0/64 |
| Fuzzy gốc | 1/14 | 0/64 |
| Fuzzy tăng gain góc từ 10° lên 40° tại trị tuyệt đối u bằng 1 | 1/14 | 0/64 |
| Ép góc lớn đến khi hai mốc hiển thị bằng nhau | 0/14 | 0/64 |
| Bù theo trạng thái với tốc độ hạ góc 0,87 rad/s | 4/14 | 10/64 |
| **Bù theo trạng thái và hạ góc nhanh có phanh** | **13/14** | **59/64** |

Ca dựng lại từ log `154 → 167 mm` đưa sai số cuối từ 12,67 mm xuống 1,63 mm và xác lập sau 2,30 s với bản bù có phanh. Ca ngưỡng 35° chạm biên vào `L`. Năm ca quét còn sai số vượt 5 mm sau khi hết lượt bù. Các kết quả trên là kết quả mô phỏng với giả thiết đã nêu. Khả năng lặp lại trên xe phụ thuộc ngưỡng lăn thực, lag servo, sụt ma sát sau khi lăn và chất lượng echo.

### Chạy lại

Trong thư mục `simulation`, dùng Python 3.10+ và GCC hoặc MinGW-w64.

```shell
python check_firmware.py
python simulate.py
```

Matplotlib dùng để vẽ đồ thị. Có thể chạy `python simulate.py --no-plot` để chỉ ghi CSV. Thư mục `simulation/results` chứa kết quả chạy đã kiểm chứng và đồ thị của ca trong ảnh. Kiểm thử firmware trên máy tính bao gồm lệnh P/F, stop, đổi điểm đặt, hai chiều bù, vùng giữ, giới hạn góc, hết thời gian bù và mất echo. Keil ARMCC5 và board thật cần xác nhận tại máy của nhóm.
