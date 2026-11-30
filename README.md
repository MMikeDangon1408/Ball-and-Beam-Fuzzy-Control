# Ball & Beam Fuzzy Control

Bài tập lớn môn **Nhập môn Điều khiển thông minh** tại Trường Đại học Bách khoa, ĐHQG-HCM. STM32F407 đọc vị trí xe lăn trên thanh bằng HC-SR04, tính lệnh điều khiển PD hoặc fuzzy Sugeno rồi phát PWM cho servo MG995. Repo có firmware Keil/CubeMX, mô hình Simulink và MATLAB GUI để gửi lệnh, theo dõi đáp ứng và lưu log.

## Lưu đồ giải thuật

- **Bản đi cùng firmware trong repo.** Tải tệp HTML và mở bằng trình duyệt. Tài liệu có 14 lưu đồ, từ `main()`, nhận lệnh USART2 và đo ECHO đến kiểm tra mẫu, PD, suy luận Sugeno, bù kẹt và ghi PWM vào TIM1. Bấm vào tên hàm trong sơ đồ để đọc mã tương ứng. [Mở tệp HTML trong repo][flow-html]
- **Bản xem trực tuyến đã chia sẻ.** Minh họa cùng luồng chương trình với cấu hình PD lúc tạo trang là $K_p=5{,}8$. Bản HTML trong repo dùng giá trị firmware hiện tại $K_p=3{,}8$. [Xem lưu đồ trực tuyến][flow-online]

~~~mermaid
flowchart TD
    A["main() khởi tạo ngoại vi"] --> B["Beam_Task() xử lý USART2"]
    R["Điểm đặt r_mm"] --> C["update() kiểm tra vị trí và lọc vận tốc"]
    B -->|"Đến lượt đo"| S["Sonar_ReadUs() đo ECHO bằng TIM2"]
    S --> C
    C -->|"Mode P, mẫu đạt"| P["PD"]
    C -->|"Mode F, mẫu đạt"| F["Sugeno, bù kẹt và giới hạn tốc độ đổi góc"]
    P --> M["Servo_CommandRad()"]
    F --> M
    M -->|"TIM1 CH1 phát PWM"| X["MG995 nghiêng thanh"]
    X -->|"Vị trí xe mới"| S
~~~

## Cấu trúc repo

| Thành phần | Mở tệp hoặc thư mục |
| --- | --- |
| Lưu đồ và trình tra mã | [docs/index.html][flow-html] |
| Firmware STM32F407 | [Ball_and_Beam_test][firmware] · [Project Keil][keil] · [Cấu hình CubeMX][ioc] |
| Mô phỏng Sugeno | [Car_and_Beam][simulation] · [FUzzy_Controller.slx][simulink] · [Fuzzy.fis][fis] |
| Giao diện điều khiển và thu log | [BallBeamGUI.m][gui] · [Hướng dẫn GUI][gui-guide] |
| Datasheet và tài liệu môn học | [Datasheet][datasheet] · [Reference_Paper][papers] |

## Firmware STM32F407

| Phần cứng | Kết nối và cấu hình |
| --- | --- |
| HC-SR04 | TRIG `PB0`, ECHO `PB1`. TIM2 đếm với bước $1\,\mu\mathrm{s}$ để đo độ rộng ECHO. |
| MG995 | `PE9`, `TIM1_CH1`. PWM 50 Hz, độ rộng xung lấy từ thanh ghi `CCR1`. |
| USB–UART | USART2 TX `PA2`, RX `PA3`. **115200 baud, 8N1**. |

Cấu hình timer và UART nằm trong [tim.c][tim], [usart.c][usart] và [Ball_and_Beam_test.ioc][ioc].

### Đo vị trí và tính điều khiển

`Beam_Task()` lên lịch đo danh định mỗi **70 ms**. `Sonar_PositionMm()` nội suy vị trí từ độ rộng ECHO. Mốc A ở $0\,\mathrm{mm}$, mốc B ở $250\,\mathrm{mm}$ theo `BB_SPAN_MM`. Với $w$ là độ rộng ECHO và $a,b$ là hai mốc đã hiệu chuẩn, $x_{\mathrm{mm}}=250(w-a)/(b-a)$.

`update()` lấy sai phân vị trí giữa hai mẫu hợp lệ và lọc bậc nhất để có $\hat v$. Cả hai bộ điều khiển dùng sai số $e=10^{-3}(r_{\mathrm{mm}}-x_{\mathrm{mm}})$ tính bằng m và nhánh vận tốc $de=-\hat v$.

| Mode | Cách tính góc |
| --- | --- |
| `P` | PD rời rạc, $\theta_P=-K_pe+K_d\hat v$. Cấu hình mặc định có $K_p=3{,}8$, $K_d=1{,}8$. |
| `F` | FIS Sugeno suy luận trực tiếp **25 luật** từ $E=\operatorname{clip}(e/0{,}048)$ và $DE=\operatorname{clip}(de/0{,}109)$, cùng giới hạn trong $[-1,1]$. Đầu ra $u$ được đổi thành $\theta_{\mathrm{FIS}}=-0{,}4363323\,u$ rad. |

Ở mode `F`, `stuck_update()` theo dõi vị trí lọc để phát hiện xe kẹt và chọn thông số riêng cho vùng gờ **80–120 mm**. Firmware cộng góc bù vào góc fuzzy, giới hạn tốc độ đổi góc ở **1,5 rad/s**, rồi mới cộng góc nhích. `Servo_CommandRad()` nội suy góc lệnh sang PWM theo hai mốc hiệu chuẩn quanh xung ngang mặc định **1470 µs**.

| Tệp nguồn | Nơi đọc hoặc chỉnh |
| --- | --- |
| [main.c][main-c] · [ball_beam.c][beam-c] | Khởi tạo ngoại vi, xử lý lệnh, kiểm tra mẫu, điều khiển và bù kẹt. |
| [hcsr04.c][sonar-c] · [mg995.c][servo-c] | Đo ECHO, nội suy vị trí và đổi góc sang PWM. |
| [beam_config.h][beam-config] | Mốc A/B, servo, gain, chu kỳ đo và ngưỡng bù kẹt. |
| [beam_fis_table.h][fis-header] | Hai tập tham số hàm thuộc và ma trận hằng số của 25 luật. `BB_HAS_FIS` và `BB_FIS_MF` đều được bật. |

### Build và vận hành

1. Mở [Ball_and_Beam_test.uvprojx][keil] trong **Keil µVision 5**, chọn **Build Target** rồi nạp STM32. Project dùng **Arm Compiler 5.06 update 6** và **Keil STM32F4xx_DFP 3.1.1** cho STM32F407VGTx.
2. Kết nối UART ở **115200 baud, 8N1**. Gửi `?` để đọc lệnh và `S` để đưa servo về mốc ngang.
3. Khi cần hiệu chuẩn, đặt xe lần lượt tại A và B, gửi `A`, `B` rồi kiểm tra tại một điểm đã biết bằng `V`. Mỗi lượt thử 21 mẫu, lấy trung vị khi có ít nhất 17 mẫu hợp lệ.
4. Đặt đích, ví dụ `R100;` cho $100\,\mathrm{mm}$ tính từ A. Khi board có mẫu vị trí hợp lệ, gửi `P` hoặc `F`.

| Lệnh | Chức năng |
| --- | --- |
| `A`, `B`, `V` | Thu hai mốc ECHO hoặc kiểm tra vị trí đã hiệu chuẩn. |
| `R<mm>;` | Đặt đích theo mm, ví dụ `R100;`. Điểm đặt lúc khởi động là 125 mm. |
| `1`, `2`, `3` | Gọi các điểm đặt nhanh. Mặc định `2` là 200 mm, `3` là 50 mm. Đặt `BB_REF1_MM` trước khi dùng phím `1`. |
| `P`, `F` | Chạy PD hoặc fuzzy Sugeno. |
| `K` | Bật hoặc tắt bù kẹt và cú nhích của mode `F`. |
| `N`, `+`, `-` | Về ngang và chỉnh xung servo trong chế độ tay. |
| `S`, `X` | Dừng điều khiển. `S` giữ xung ngang, `X` tắt PWM. |

Khi đang chạy tự động, firmware giữ PWM ở mẫu ECHO lỗi đầu tiên. Hai mẫu lỗi liên tiếp đưa servo về ngang và chuyển sang mode `M`. Log chính có `t_ms`, `r_mm`, `x_mm`, `v_mm_s`, `ok` và `pwm_us`. Mode `F` còn ghi `E_milli`, `DE_milli`, `u_milli` và các góc tính theo mili độ, gồm góc fuzzy yêu cầu, góc sau giới hạn tốc độ, góc bù và góc nhích. [Chi tiết luồng xử lý và log][flow-html]

## Mô phỏng và MATLAB GUI

**Simulink.** Từ thư mục gốc repo trong MATLAB R2024b, chạy đoạn dưới đây rồi bấm **Run**. `thongso.m` nạp tham số cho mô hình xe trên thanh, với chu kỳ mẫu khai báo $T_s=0{,}01\,\mathrm{s}$. Bộ Sugeno trong thư mục có hai đầu vào `e`, `de` và 25 luật. [Mô hình và tệp tham số][simulation]

~~~matlab
cd(fullfile('Ball-and-Beam-Fuzzy-Control', 'Ball_Beam', ...
            'Ball-and-Beam-Fuzzy-Control', 'Car_and_Beam'))
thongso
open_system('FUzzy_Controller')
~~~

**MATLAB GUI.** Trở lại gốc repo, chạy các lệnh dưới đây hoặc mở `Mo_Ball_Beam_GUI.cmd` trong thư mục `Ball_Beam`. Có thể chọn **Chạy thử** để xem dữ liệu mô phỏng. Khi đo thật, đóng Hercules nếu đang giữ cổng COM, kết nối board và dùng GUI để đặt đích, theo dõi đáp ứng, xuất CSV hoặc lưu hình. Tab FIS dùng **Fuzzy Logic Toolbox**. [Hướng dẫn GUI][gui-guide]

~~~matlab
cd(fullfile('Ball-and-Beam-Fuzzy-Control', 'Ball_Beam'))
BallBeamGUI
~~~

## Tài liệu tham khảo và giấy phép

- Cristiano Osinski và cộng sự, *Control of Ball and Beam System Using Fuzzy PID Controller*, INDUSCON 2018. [DOI 10.1109/INDUSCON.2018.8627251](https://doi.org/10.1109/INDUSCON.2018.8627251)
- [MIT License của repo][license]
- Giấy phép thư viện đi kèm project. [STM32F4 HAL][hal-license] · [CMSIS][cmsis-license] · [CMSIS Device][device-license]

[flow-html]: docs/index.html
[flow-online]: https://so-do-stm32-ball-and-beam.juicygoat16.chatgpt.site
[firmware]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test
[keil]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/MDK-ARM/Ball_and_Beam_test.uvprojx
[ioc]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Ball_and_Beam_test.ioc
[simulation]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Car_and_Beam
[simulink]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Car_and_Beam/FUzzy_Controller.slx
[fis]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Car_and_Beam/Fuzzy.fis
[gui]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/BallBeamGUI.m
[gui-guide]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/HUONG_DAN_GUI.md
[datasheet]: Ball-and-Beam-Fuzzy-Control/Datasheet
[papers]: Ball-and-Beam-Fuzzy-Control/Reference_Paper
[main-c]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Core/Src/main.c
[beam-c]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Core/Src/ball_beam.c
[sonar-c]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Core/Src/hcsr04.c
[servo-c]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Core/Src/mg995.c
[tim]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Core/Src/tim.c
[usart]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Core/Src/usart.c
[beam-config]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Core/Inc/beam_config.h
[fis-header]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Core/Inc/beam_fis_table.h
[license]: LICENSE
[hal-license]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Drivers/STM32F4xx_HAL_Driver/LICENSE.txt
[cmsis-license]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Drivers/CMSIS/LICENSE.txt
[device-license]: Ball-and-Beam-Fuzzy-Control/Ball_Beam/Ball-and-Beam-Fuzzy-Control/Ball_and_Beam_test/Drivers/CMSIS/Device/ST/STM32F4xx/LICENSE.txt
