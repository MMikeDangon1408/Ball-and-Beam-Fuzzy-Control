# Ball-and-Beam-Fuzzy-Control

Simulink models and STM32F407 firmware for ball-and-beam fuzzy control

Bài tập lớn môn **Nhập môn Điều khiển thông minh** tại Trường Đại học Bách khoa, ĐHQG-HCM. Mục tiêu là điều khiển vị trí quả bóng trên thanh nghiêng và khảo sát khả năng bám điểm đặt, đáp ứng khi có nhiễu của bộ PD và các cấu trúc điều khiển mờ.

## Nguyên lý hoạt động

Servo MG995 thay đổi góc nghiêng của thanh, làm quả bóng lăn dọc theo thanh. Cảm biến HC-SR04 đặt ở một đầu thanh đo khoảng cách tới bóng. STM32F407 quy đổi số đo thành vị trí, so sánh với điểm đặt và phát PWM cho servo.

```mermaid
flowchart TD
    R["Vị trí đặt"] --> C["Bộ điều khiển trên STM32F407"]
    C -->|PWM| M["Servo MG995"]
    M -->|Góc nghiêng| B["Thanh và quả bóng"]
    B -->|Vị trí bóng| S["Cảm biến HC-SR04"]
    S -->|Độ rộng xung ECHO| C
```

| Thành phần | Vai trò | Tín hiệu trong firmware |
| --- | --- | --- |
| STM32F407VGTx | Đo xung, tính điều khiển và truyền dữ liệu | TIM2, TIM1 và USART2 |
| HC-SR04 | Đo vị trí dọc thanh qua thời gian phản hồi siêu âm | TRIG trên `PB0`, ECHO trên `PB1`. TIM2 đo độ rộng ECHO theo µs |
| MG995 | Thay đổi góc nghiêng qua cơ cấu tay đòn | PWM 50 Hz từ `PE9` (`TIM1_CH1`) |
| UART | Gửi lệnh hiệu chuẩn, chọn điểm đặt và ghi dữ liệu | `PA2` (TX), `PA3` (RX), **115200 baud, 8N1** |

## Mô hình và bộ điều khiển

Trong mô hình Simulink, $x$ là vị trí dọc thanh, $\theta$ là góc tay đòn servo và $\alpha$ là góc nghiêng của thanh. Khối **Ball-Beam Lagrangian Model** tính gia tốc dọc thanh theo biểu thức dưới đây. $m$, $R$ và $J$ lần lượt là khối lượng, bán kính và mômen quán tính của bóng, $g$ là hệ số trọng trường có dấu, $L$ là chiều dài thanh và $d$ là chiều dài tay đòn trong mô hình.

```math
\alpha=\frac{d}{L}\theta,
\qquad
J=\frac{2}{5}mR^2,
\qquad
\ddot{x}=\frac{mx\dot{\alpha}^{2}-mg\sin\alpha}{m+J/R^2}.
```

| Mô hình chính | Cấu trúc điều khiển | Tín hiệu để quan sát |
| --- | --- | --- |
| [Fuzzy_PD.slx](Ball-and-Beam-Fuzzy-Control/simulation/gain_scheduling/Fuzzy_PD.slx) | Hai nhánh dùng cùng mô hình đối tượng. Nhánh chuẩn dùng $K_p=12$, $K_i=0$, $K_d=7$. Nhánh gain scheduling dùng [Mamdani FIS 9 luật](Ball-and-Beam-Fuzzy-Control/simulation/gain_scheduling/Fuzzy_BnB.fis) nhận sai số và biến thiên sai số đã chuẩn hóa. Cấu hình hiện tại điều chỉnh $K_p$ và giữ $K_d=7$. | `Scope` cho vị trí và điểm đặt, `Theta` và `Theta1` cho góc lệnh |
| [FUzzy_Controller.slx](Ball-and-Beam-Fuzzy-Control/simulation/direct_fuzzy/FUzzy_Controller.slx) | [Sugeno FIS 25 luật](Ball-and-Beam-Fuzzy-Control/simulation/direct_fuzzy/Fuzzy.fis) tính đầu ra chuẩn hóa từ sai số và biến thiên sai số. Đầu ra qua hệ số $\pi/3$ để thành góc lệnh tính theo radian. Mô hình có một nhánh đặt nhiễu và một nhánh chuẩn. | `Scope5` cho nhánh có nhiễu, `Scope2` cho nhánh còn lại |

Hai tệp `thongso.m` đặt $T_s=0.01\,\text{s}$ và dùng bộ tham số cơ khí, quy ước dấu của $g$ riêng. Đoạn A–B trên phần cứng được đặt bằng `BB_SPAN_MM`.

### Chạy mô phỏng

Các tệp `.slx` được lưu bằng **MATLAB R2024b**. Cần có **Simulink**, **Fuzzy Logic Toolbox** và **Control System Toolbox**. Đặt **Current Folder** của MATLAB tại gốc repo, rồi chạy đoạn lệnh cho mô hình gain scheduling.

```matlab
cd(fullfile('Ball-and-Beam-Fuzzy-Control', 'simulation', 'gain_scheduling'))
thongso
open_system('Fuzzy_PD')
```

Với mô hình fuzzy xuất góc trực tiếp, bắt đầu lại từ gốc repo và chạy đoạn lệnh sau.

```matlab
cd(fullfile('Ball-and-Beam-Fuzzy-Control', 'simulation', 'direct_fuzzy'))
thongso
open_system('FUzzy_Controller')
```

Bấm **Run** và mở Scope tương ứng. Mỗi thư mục cũng có một mô hình `mophong.slx` dùng tệp tham số cùng thư mục. Bản [mophong.slx trong direct_fuzzy](Ball-and-Beam-Fuzzy-Control/simulation/direct_fuzzy/mophong.slx) đọc dữ liệu kịch bản từ [Fuzzy_PID.mat](Ball-and-Beam-Fuzzy-Control/simulation/direct_fuzzy/Fuzzy_PID.mat).

## Firmware và hiệu chuẩn

[ball_beam.c](Ball-and-Beam-Fuzzy-Control/firmware/Ball_and_Beam_test/Core/Src/ball_beam.c) điều phối thu mẫu, chế độ làm việc và tính điều khiển. [hcsr04.c](Ball-and-Beam-Fuzzy-Control/firmware/Ball_and_Beam_test/Core/Src/hcsr04.c) đo xung và quy đổi vị trí. [mg995.c](Ball-and-Beam-Fuzzy-Control/firmware/Ball_and_Beam_test/Core/Src/mg995.c) nội suy góc lệnh sang độ rộng xung PWM theo các mốc đã hiệu chuẩn.

### Đo vị trí và đóng vòng

Firmware dùng hai vạch hiệu chuẩn A và B trên thanh. A là đầu gần cảm biến và được quy ước là $0\,\text{mm}$. B là đầu xa, cách A một đoạn $L_{AB}=270\,\text{mm}$ theo cấu hình hiện tại. Với $t_A$ và $t_B$ là độ rộng ECHO đo tại hai vạch, vị trí $x_{\mathrm{mm}}$ của bóng ứng với xung $t_{\mathrm{ECHO}}$ được nội suy theo công thức sau.

```math
x_{\mathrm{mm}} = L_{AB}\frac{t_{\mathrm{ECHO}}-t_A}{t_B-t_A}.
```

Lịch đọc cảm biến đặt khoảng thời gian tối thiểu **70 ms** giữa hai lượt đo. Firmware dùng chênh lệch vị trí và thời gian giữa hai mẫu hợp lệ để ước lượng vận tốc, rồi lọc bậc nhất trước khi dùng cho nhánh D. Trong chế độ PD, $e=x_{\mathrm{ref}}-x$ và tín hiệu nhánh D lấy theo $-\hat v$. Góc lệnh được quy đổi sang PWM theo mốc ngang và hai mốc lệch góc đã đo trên cơ cấu.

Chế độ fuzzy trên STM32 dùng bảng tra và nội suy song tuyến tính. Bảng một đầu ra tạo lệnh góc, còn bảng hai đầu ra dùng trọng số nhân với $K_p$ và $K_d$ nền. Trong `Fuzzy_PD.slx`, đầu ra FIS đi qua nhánh **cộng hiệu chỉnh** vào gain nền. Khi dùng [export_beam_fis.m](Ball-and-Beam-Fuzzy-Control/firmware/Ball_and_Beam_test/export_beam_fis.m) để tạo bảng, cần đối chiếu cách áp dụng đầu ra FIS, đơn vị và dấu của góc, hệ số chuẩn hóa và chu kỳ lấy mẫu.

### Build và giao tiếp UART

1. Mở [Ball_and_Beam_test.uvprojx](Ball-and-Beam-Fuzzy-Control/firmware/Ball_and_Beam_test/MDK-ARM/Ball_and_Beam_test.uvprojx) trong **Keil µVision 5**. Target dùng **Arm Compiler 5.06 update 6** và device pack **Keil STM32F4xx_DFP 3.1.1**. Cấu hình chân và timer nằm trong [Ball_and_Beam_test.ioc](Ball-and-Beam-Fuzzy-Control/firmware/Ball_and_Beam_test/Ball_and_Beam_test.ioc).
2. Chọn **Project → Build Target**. Khi chạy trên board, mở terminal UART đúng cấu hình và gửi một ký tự `?` để xem lệnh.
3. Giữ bóng yên tại A rồi gửi `A`. Lặp lại ở B với `B`. Mỗi lượt thu 21 mẫu và dùng trung vị nếu có ít nhất 17 mẫu hợp lệ. Khi có `ready=1`, đặt bóng tại một vị trí đã biết và gửi `V` để kiểm tra giá trị `batch_x_mm`.

| Lệnh | Chức năng |
| --- | --- |
| `A`, `B`, `V` | Thu mẫu tại hai vạch hiệu chuẩn hoặc kiểm tra vị trí tại một điểm |
| `N`, `+`, `-` | Về mốc ngang và tăng hoặc giảm độ rộng xung khi ở chế độ tay |
| `1`, `2`, `3` | Đổi điểm đặt sang 90, 135 hoặc 180 mm tính từ A với đoạn đo 270 mm |
| `P`, `F` | Yêu cầu chế độ PD hoặc fuzzy sau khi hiệu chuẩn và cấu hình bộ điều khiển |
| `S`, `X` | Dừng điều khiển và về mốc ngang hoặc tắt phát PWM |

Khi có vị trí đã hiệu chuẩn, firmware ghi `t_ms`, `r_mm`, `x_mm`, `v_mm_s`, `ok` và `pwm_us` qua UART. Trong chế độ tự động, firmware đưa servo về mốc ngang khi mẫu vị trí lỗi và chuyển sang chế độ tay nếu lỗi lặp lại hai mẫu liên tiếp.

**Trạng thái hiện tại.** Firmware khởi động với PWM tắt. Bản trong repo phục vụ đo, kiểm tra servo và hiệu chuẩn. Cặp A/B lưu sẵn trong [beam_config.h](Ball-and-Beam-Fuzzy-Control/firmware/Ball_and_Beam_test/Core/Inc/beam_config.h) có chênh lệch 2262 µs, ngoài khoảng 1260–1890 µs mà cấu hình đoạn đo 270 mm chấp nhận. Cần đo lại A/B, hiệu chuẩn servo và đặt gain PD trước khi dùng `P`. Chế độ `F` còn cần bảng tra và hệ số chuẩn hóa. [beam_fis_table.h](Ball-and-Beam-Fuzzy-Control/firmware/Ball_and_Beam_test/Core/Inc/beam_fis_table.h) hiện đặt `BB_HAS_FIS = 0`.

## Tài liệu tham khảo và giấy phép

- Cristiano Osinski và cộng sự, *Control of Ball and Beam System Using Fuzzy PID Controller*, INDUSCON 2018. [DOI 10.1109/INDUSCON.2018.8627251](https://doi.org/10.1109/INDUSCON.2018.8627251)
- Mô hình đối tượng tham chiếu. [ballcl.slx trong Project-I-Ball-And-Beam-Control](https://github.com/gavnk/Project-I-Ball-And-Beam-Control/blob/main/ballcl.slx)
- Giấy phép tại gốc repo. [MIT License](LICENSE)
- Giấy phép của thư viện đi kèm firmware. [STM32F4 HAL](Ball-and-Beam-Fuzzy-Control/firmware/Ball_and_Beam_test/Drivers/STM32F4xx_HAL_Driver/LICENSE.txt) · [CMSIS](Ball-and-Beam-Fuzzy-Control/firmware/Ball_and_Beam_test/Drivers/CMSIS/LICENSE.txt) · [CMSIS Device](Ball-and-Beam-Fuzzy-Control/firmware/Ball_and_Beam_test/Drivers/CMSIS/Device/ST/STM32F4xx/LICENSE.txt)
