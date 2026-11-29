# Car and Beam với lệnh G phát hiện xe kẹt

Gói này chạy độc lập với bản bù ma sát trước. Trong firmware mới, `P` chạy PD, `F` gọi đúng `compensate_stiction()` cũ, và `G` gọi bộ giám sát tiến triển mới. Bảng Sugeno và `beam_stiction.h` có nội dung giống bản trước. Kiểm thử hồi quy cho `P` và `F` so sánh từng PWM và dòng UART trên cùng chuỗi mẫu, với cả nhận polling và ngắt.

## 1. Phát hiện xe thiếu tiến triển

Thay việc so sánh bằng tuyệt đối của `E` và `DE` bằng việc đo độ tiến về điểm đặt trên một khoảng thời gian. Nếu `E` bị kẹp hoặc hai số hiển thị làm tròn, chúng có thể lặp lại dù xe đang lăn. Nhiễu echo tạo trường hợp ngược lại, tức số đọc thay đổi dù xe gần như đứng yên.

Với $s=\operatorname{sgn}(r-x)$ và $x_a$ là vị trí đầu cửa sổ, độ tiến về đích là $\Delta x_\parallel=s(x-x_a)$. Mặc định `G` coi là đủ tiến triển nếu $\Delta x_\parallel\ge2.5$ mm. Cửa sổ sau khởi động dài 700 ms. Bộ điều khiển chỉ tăng góc khi xe gần đứng yên, còn xa vùng giữ, có số đo vị trí hợp lệ và còn giới hạn thử.

| Pha `stl` | Hoạt động |
|---|---|
| `T` | Chạy FIS và kiểm tra tiến triển. Sau khoảng 350 ms đứng yên lúc đầu có thể dùng một nhịp khởi động từ ngưỡng lăn đã đo. Nếu xe tự lăn, cửa sổ theo dõi thường áp dụng tiếp. |
| `B` | Nâng góc theo chiều sai số, tối đa 1,4 s. Góc đầu lấy từ ngưỡng cùng chiều cộng biên 1,2°. Chỉ tăng góc ở lần sau nếu lần trước hết thời gian và chưa có chuyển động. Với ba lần hụt liên tiếp, các mức tiến dần đến trần đã đặt. |
| `R` | Nhả góc khi thấy chuyển động, vào dung sai hoặc phải kết thúc nhịp bù. Khi còn xa đích, chuyển về bám fuzzy có hỗ trợ lăn. Khi gần đích, hãm theo vận tốc rồi đánh giá lại. |
| `H` | Về ngang khi xe gần đứng yên trong ±4 mm. Bám lại khi sai số lớn hơn 7 mm. |
| `L` | Về ngang và chốt lỗi. `reason=J` là hết lượt thử, `A` là ngưỡng chạm trần góc, `E` là điều kiện mép ray. |

Giới hạn mặc định là 3 lượt khi chưa cải thiện khoảng cách tới đích ít nhất 7 mm và 12 lượt cho cùng điểm đặt. Mức bù lăn là một phần ngưỡng khởi động, mặc định 0,55. Mức này giảm khi gần đích hoặc tốc độ tăng và chỉ cộng vào lệnh fuzzy khi xe đang lăn về đích và FIS còn yêu cầu đẩy cùng chiều. Bộ giới hạn góc của servo vẫn áp dụng.

Một xe bị ép vào ray hoặc có vật cản cứng có thể cho log giống ma sát nghỉ. Firmware chỉ thấy kết quả đo vị trí. Sau ngân sách thử, về ngang và kiểm tra cơ khí. Chênh lệch ma sát nghỉ và ma sát động cũng có thể gây vọt lố khi tiếp tục giữ góc lớn sau khi xe đã lăn. [Olsson và Åström, Friction Generated Limit Cycles](https://portal.research.lu.se/en/publications/friction-generated-limit-cycles/)

## 2. Cài và thử tại bàn

1. Chép `Core/Src/ball_beam.c` và `Core/Inc/beam_stall.h` vào bản sao của project Keil đang dùng. Bản này cũng cần `beam_stiction.h` và `beam_fis_table.h`. Nếu đang dùng bản bù cũ, hai header đó đã có. Gói đi kèm hai bản tương ứng.
2. Giữ `beam_config.h` theo hiệu chuẩn xe. Nhập các thông số mới dưới đây trước `#endif`. Hai giá trị 20°/24° chỉ là ví dụ mô phỏng. Từ firmware, tài liệu và mô phỏng, góc ở đây là góc lệch tay servo tính từ ngang.

```c
#define BB_STICTION_NEG_DEG     20.0f  /* x tang, xe di ve B */
#define BB_STICTION_POS_DEG     24.0f  /* x giam, xe di ve A */
#define BB_STALL_MAX_BOOST_DEG  32.0f  /* tran bu phai nam trong gioi han da kiem tra */
#define BB_STALL_WAIT_MS        700U
#define BB_STALL_PROGRESS_MM   2.5f
```

3. Đo ngưỡng theo **từng chiều và tại vài vị trí**. Gửi `N` để ngang. Giữ xe đứng, dùng `+` hoặc `-` đến lúc vừa tự lăn, ghi `pwm_us` và vị trí, rồi gửi `S`. Làm 2–3 lượt mỗi chiều. Chọn ngưỡng khởi động đại diện từ các lượt lặp lại được. Ghi riêng những vị trí chỉ chạy khi tác động tay để kiểm tra bánh và ray. Với hiệu chuẩn cũ 1470 µs ngang, 1060 µs ở −35° và 1920 µs ở +35°, công thức đổi sang độ lớn góc là
   $$
   \theta_{s,-}=35^\circ\frac{1470-p_-}{410},\qquad
   \theta_{s,+}=35^\circ\frac{p_+-1470}{450}.
   $$
   Xe về B có $x$ tăng và dùng xung $p_-<1470$. Xe về A có $x$ giảm và dùng xung $p_+>1470$. Thay số theo hiệu chuẩn đang dùng nếu chúng đã đổi. `G` yêu cầu ít nhất một ngưỡng dương. Giá trị `0.0f` tắt nhịp bù theo chiều tương ứng.
4. Rebuild và nạp. Gắn chặn mềm hai đầu. Gửi `S`, đặt điểm đích ở vùng giữa, chờ `ok=1` và thử `F` trước để có mốc. Sau đó đưa xe về cùng vị trí và thử `G`. Dùng `R<mm>;` hoặc `1/2/3` để đặt đích. `G` giữ điểm đặt cách hai đầu ít nhất 20 mm, có thể bắt đầu gần đầu ray khi hướng lệnh là đi vào trong. Nếu gặp `L`, đọc lý do và kiểm tra trước khi thử lại. Chọn điểm đặt mới hoặc `S` rồi `G` để đặt lại ngân sách. `S` đưa thanh về ngang, xe đang lăn có thể còn quán tính.
5. Lưu `t_ms, x_mm, r_mm, v_mm_s, pwm_us` cùng dòng `G stl=… reason=… pulses=… spot=… theta_cmd_mdeg=…`. Có thể đặt tạm `BB_LOG_PERIOD_MS=70U` để thấy chuyển pha. Khi dùng một bộ mẫu đứng yên, chọn ngưỡng tiến triển lớn hơn độ nhảy đo bình thường. Nếu xe lăn chậm mà bị kích bù, xem tốc độ thật và thử kéo dài cửa sổ trước. Các số 2,5 mm và 700 ms tương ứng khoảng 3,6 mm/s khi quy ra vận tốc tiến trung bình.

Nếu muốn tắt riêng hỗ trợ lăn của `G`, đặt `BB_STALL_ROLL_RATIO 0.0f` trong `beam_config.h`. `F` vẫn dùng thuật toán bù cũ. Trần `BB_STALL_MAX_BOOST_DEG` áp dụng cho nhịp bù. Các lệnh nạp servo đều được kẹp bằng hai mốc góc cơ khí. Chọn trần thấp hơn hoặc bằng góc đã kiểm tra an toàn thực tế.

## 3. Thử mô phỏng

Mô phỏng chạy `ball_beam.c` với HAL giả lập, cảm biến lượng tử và thêm nhiễu. Mô hình xe gồm servo có trễ, ma sát nghỉ và ma sát khi lăn. Các thử nghiệm chèn một hoặc hai điểm giữ xe đến khi góc vượt ngưỡng tại vị trí đó, một vùng tăng cản dài, hoặc một vật cản cứng. Thử cả chiều tăng lẫn giảm $x$, mức nhiễu cao và lấy mẫu 100 ms. Các mức ma sát, trễ và nhiễu là giả thiết. Mô hình có chu kỳ điều khiển 70 ms ở ca chuẩn và bước tích phân 2 ms.

Bảng chính dùng cùng một FIS với hệ số góc danh định 10° cho cả năm phương án. Chỉ số “đạt” yêu cầu sai số thực trong mô hình ≤5 mm và tốc độ ≤10 mm/s tới hết lượt 19 s, ít nhất 1 s trong vùng. Ba ca cần dừng được chấm theo việc khóa và về ngang. Biến thể so bằng nhau dùng `E_milli` và `DE_milli`, cùng nhịp khởi động và một bộ đếm chờ 700 ms.

| Phương án | Đạt vị trí trong 11 ca | Dừng ở 3 ca nguy cơ | Đạt vị trí sau quét 48 ca |
|---|---:|---:|---:|
| F bù theo vùng gần đích | 0/11 | 0/3 | 0/48 |
| Bù một lần lúc đầu | 0/11 | 3/3 | 0/48 |
| Chờ hai giá trị E, DE bằng nhau | 0/11 | 1/3 | 0/48 |
| Kiểm tra tiến triển, không hỗ trợ lăn | 9/11 | 3/3 | 32/48 |
| **G kiểm tra tiến triển và hỗ trợ lăn** | **9/11** | **3/3** | **41/48** |

Trong 48 ca quét với gain 10°, G thoát được 45/46 lần thực sự tới điểm kẹt. Hai xe dừng trước khi chạm điểm kẹt được mô phỏng. Ca đi từ 66 đến 169 mm qua điểm kẹt 105 mm xác lập sau 10,36 s, sai số cuối 3,65 mm. G cho lệnh ngang sau 8,12 s trong ca cản cứng. Hai ca phục hồi định sẵn còn lỗi gồm vùng cản rộng và nhiễu vị trí 0,65 mm RMS. Với gain 40°, G thoát 48/48 điểm kẹt và xác lập 40/48 ca quét. Kết quả gain 40° nằm trong hai CSV tiền tố `gain40_`. Các lượt quét là phép thử độ nhạy trên mô hình.

Chạy lại từ thư mục `simulation` với Python 3.10+ và GCC hoặc MinGW-w64.

```shell
python check_firmware.py
python simulate.py
python simulate.py --gain-deg 40 --out results_40
```

Matplotlib dùng cho đồ thị. Có thể dùng `--no-plot` để xuất CSV. Đã chạy C với HAL giả lập và thử tiến triển chậm, hai chiều, kẹt giữa đường, đổi điểm đặt, mất echo, biên góc và lệnh dừng. Cần build bằng Keil và xác nhận ngưỡng, echo và khả năng hãm trên xe thật.
