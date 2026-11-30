# Ball and Beam Fuzzy Control

Bài tập lớn môn Nhập môn Điều khiển thông minh tại Trường Đại học Bách khoa, ĐHQG-HCM. Hệ thống điều chỉnh góc nghiêng của thanh bằng servo MG995 để đưa quả bóng về vị trí đặt. STM32F407 đọc cảm biến siêu âm HC-SR04 và điều khiển servo bằng PWM.

## Mô phỏng Simulink

Các mô hình được lưu bằng **MATLAB R2024b**. Để chạy cần Simulink, Fuzzy Logic Toolbox và Control System Toolbox.

| Thư mục | Mô hình | Nội dung |
| --- | --- | --- |
| [simulation/gain_scheduling](simulation/gain_scheduling) | `Fuzzy_PD.slx` | Mô hình có nhánh PD và nhánh dùng Mamdani FIS để điều chỉnh gain PD. |
| [simulation/direct_fuzzy](simulation/direct_fuzzy) | `FUzzy_Controller.slx` | FIS Sugeno nhận sai số vị trí và biến thiên sai số, rồi tạo lệnh cho nhánh điều khiển góc. |

Đặt **Current Folder** của MATLAB tại thư mục gốc repo. Để mở mô hình fuzzy điều chỉnh gain, chạy đoạn lệnh dưới đây.

```matlab
cd(fullfile('simulation', 'gain_scheduling'))
thongso
open_system('Fuzzy_PD')
```

Bấm **Run** trong Simulink. Xem **Scope** để đọc đáp ứng vị trí và **Theta** hoặc **Theta1** để xem lệnh góc. Có thể chạy từ Command Window bằng `sim('Fuzzy_PD')`.

Để chạy bản fuzzy xuất lệnh trực tiếp, bắt đầu lại từ thư mục gốc repo và chạy đoạn lệnh dưới đây.

```matlab
cd(fullfile('simulation', 'direct_fuzzy'))
thongso
open_system('FUzzy_Controller')
```

Bấm **Run** rồi xem **Scope5** và **Scope2**. Mỗi thư mục có bộ biến workspace và FIS riêng. Khi mở `mophong.slx`, chạy `thongso` trong cùng thư mục. Bản `mophong.slx` trong `direct_fuzzy` còn đọc kịch bản từ `Fuzzy_PID.mat`.

## Firmware STM32F407

Mở [Ball_and_Beam_test.uvprojx](firmware/Ball_and_Beam_test/MDK-ARM/Ball_and_Beam_test.uvprojx) trong Keil µVision 5 và chọn **Project → Build Target**. Target dùng **Arm Compiler 5.06 update 6** và cấu hình device pack **Keil STM32F4xx_DFP 3.1.1** cho STM32F407VGTx. Tệp [Ball_and_Beam_test.ioc](firmware/Ball_and_Beam_test/Ball_and_Beam_test.ioc) lưu cấu hình STM32CubeMX.

| Tín hiệu | Chân STM32 |
| --- | --- |
| HC-SR04 TRIG | PB0 |
| HC-SR04 ECHO | PB1 |
| MG995 PWM, TIM1_CH1 | PE9 |
| USART2 TX / RX | PA2 / PA3 |

UART dùng **115200 baud, 8N1**. Gửi `?` để xem danh sách lệnh. Các lệnh `A`, `B`, `V` phục vụ thu mẫu, `N` đưa servo về mốc ngang và `X` tắt PWM.

Firmware khởi động ở chế độ tắt PWM. Trước khi thử điều khiển tự động, cập nhật thông số đo, servo và gain trong [beam_config.h](firmware/Ball_and_Beam_test/Core/Inc/beam_config.h). Chế độ fuzzy dùng bảng tra được tạo bằng [export_beam_fis.m](firmware/Ball_and_Beam_test/export_beam_fis.m) và hệ số chuẩn hóa tương ứng. [beam_fis_table.h](firmware/Ball_and_Beam_test/Core/Inc/beam_fis_table.h) hiện để `BB_HAS_FIS = 0`.

## Tài liệu tham khảo

- Cristiano Osinski và cộng sự, *Control of Ball and Beam System Using Fuzzy PID Controller*, INDUSCON 2018. [DOI 10.1109/INDUSCON.2018.8627251](https://doi.org/10.1109/INDUSCON.2018.8627251)
- Mô hình plant dùng để tham chiếu, [ballcl.slx trong Project-I-Ball-And-Beam-Control](https://github.com/gavnk/Project-I-Ball-And-Beam-Control/blob/main/ballcl.slx).
- HAL và CMSIS đi kèm firmware giữ các thông báo bản quyền và tệp giấy phép trong `Drivers/`. [STM32CubeF4](https://github.com/STMicroelectronics/STM32CubeF4)

