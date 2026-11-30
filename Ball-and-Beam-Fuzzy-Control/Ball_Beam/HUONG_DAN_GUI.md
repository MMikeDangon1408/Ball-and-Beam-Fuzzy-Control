# Ball & Beam GUI

Mở `Mo_Ball_Beam_GUI.cmd` hoặc chuyển **Current Folder** của MATLAB tới thư mục này và chạy `BallBeamGUI`. GUI được phát triển trên MATLAB R2024b. Tab **FIS** dùng Fuzzy Logic Toolbox. Bấm **Chạy thử** để luyện thao tác trên dữ liệu mô phỏng trước khi kết nối.

## Dùng project Ball_and_Beam_test của nhóm

Mở `Ball_and_Beam_test/MDK-ARM/Ball_and_Beam_test.uvprojx` trong bản sao đặt cạnh GUI. Khi muốn sửa FIS của project đó, chọn thư mục `Ball_and_Beam_test` ở tab **FIS**. Thư mục này có `.ioc`, `MDK-ARM`, `Core`, `Drivers` và `Fuzzy.fis`. Các đường dẫn file nguồn trong project Keil đã được kiểm tra tương đối theo cấu trúc này.

Project này dùng `BB_FIS_MF` để suy luận trực tiếp. Tab FIS nhận dạng kiểu header và xuất lại hai mảng hàm thuộc cùng ma trận 25 hằng số luật theo định dạng đó. Khi đã nạp bản code này, tab **Control** có thể dùng để gửi lệnh `P`, `F`, `S`, `X`, `R<mm>;` và đọc log UART có `t_ms` ở 115200 baud. Gửi `?` để đọc các lệnh và mốc điểm đặt do board báo. Lệnh `K` dùng để chuyển trạng thái bù kẹt theo firmware này. Nút **Đọc STM32**, ghi gain qua UART, bật log từng mẫu từ GUI và **Fuzzy G** cần firmware hỗ trợ các lệnh tương ứng. Dùng mục tích hợp ở cuối tài liệu cho nhánh firmware GUI ZE nội suy.

### Thực hành sửa một luật

1. Vào **FIS → Chọn dự án Keil** rồi chọn `FIS_Test_1_luat`, nơi chỉ chứa nguồn FIS để kiểm tra. Dòng trạng thái xác nhận 10 hàm thuộc và 25 luật khớp header. Trên cả hai ngõ vào, ZE dùng `trapmf [-0.5 -0.2 0.2 0.5]`.
2. Ô hàng `NS` (e), cột `ZE` (de) ban đầu là `NS` với hằng số `-0.25`. Bản test đã được lưu với ô này thành `ZE` với hằng số `0`. Để lặp lại, bấm đúp vào ô và chọn `NS`, bấm **Cập nhật nguồn Keil**, rồi chọn `ZE` và lưu lần nữa.
3. GUI ghi `Fuzzy.fis` và `Core/Inc/beam_fis_table.h`, đồng thời lưu bản trước mỗi lần ghi trong `fis_backups`. Ô này tương ứng `bb_table_1[1][2]` trong C. Thử nghiệm này dùng để tập thao tác. Với project thật, cân nhắc luật theo mục tiêu điều khiển của nhóm, sau đó Rebuild All và nạp mới để áp dụng.

## Một phiên đo

1. Đóng cổng COM trong Hercules. Trong GUI, **Quét cổng**, chọn COM của USB–UART, giữ `115200` nếu project Keil cũng dùng tốc độ này, rồi bấm **Kết nối**. GUI dùng 8N1 và tắt điều khiển luồng.
2. Bấm **Đọc STM32** để xem hệ số đang dùng. Khi gói firmware GUI đã được nạp và USART2 đã bật ngắt, chọn **Log mỗi lần đọc cảm biến** để STM32 phát log từng lần đo ngoài lúc thu A/B/V. Bỏ tick để về nhịp log mặc định của firmware.
3. Chọn **Về ngang · S**, đặt xe trong vùng đo và chờ ô **Cảm biến** báo hợp lệ. Nhập điểm đặt theo mm và bấm **Gửi**. Chọn **Chạy PD**, **Fuzzy** hoặc **Fuzzy G**. Ô đầu cửa sổ hiển thị chế độ board đã báo về. PD là nhánh PID với \(K_i=0\). Fuzzy G có thêm logic xử lý kẹt sẵn trong firmware.
4. Bấm **Về ngang · S** để dừng tự động và giữ xung ngang, hoặc **Tắt PWM · X** để tắt xung servo. Gửi lệnh dừng phù hợp trước khi **Ngắt COM**.

**Nhật ký UART** hiển thị RX/TX theo Text hoặc Hex. **Giữ log** giữ nguyên khung hiển thị để đọc và sao chép trong khi dữ liệu vẫn được thu. Ô **Gửi TX** nhận ASCII hoặc từng cặp byte hex, ví dụ `R125;` và `52 31 32 35 3B` gửi cùng một lệnh. Chọn đuôi CR/LF khi cần. Các lệnh `A`, `B`, `V`, `N`, `+`, `-`, `1`, `2`, `3`, `?` cũng có trong danh sách **Lệnh nhanh**.

| Nút xuất | Tệp |
| --- | --- |
| TXT | Toàn bộ RX/TX của phiên, theo Text hoặc Hex đang chọn. Nhật ký trên màn hình hiển thị các dòng gần nhất. |
| CSV | Mẫu đã giải mã, kèm timestamp STM32, thời điểm PC nhận, nguồn đồng hồ, số thứ tự mẫu và các trường chẩn đoán có trong firmware. |
| FIG | Đồ thị MATLAB mở được bằng `openfig`. Bao gồm vị trí, điểm đặt, vận tốc, PWM và góc fuzzy nếu có. Dữ liệu mẫu đầy đủ nằm trong `UserData.samples`. |

Đồ thị dùng `t_ms` lấy ngay trước khi STM32 kích đo HC-SR04. Cửa sổ hiển thị lấy mẫu đầu làm mốc 0 s và vẫn giữ khoảng thời gian thực giữa các mẫu. Các bản log thiếu `t_ms` dùng thời điểm máy tính nhận UART và được ghi rõ trên biểu đồ. `ok=0` tạo khoảng trống trên đường vị trí. `seq_gap` ghi số lần đo nằm giữa các mẫu nhận được. Nhịp log thưa và đo A/B/V cũng có thể tạo khoảng cách này. **Giữ đồ thị** dừng cập nhật hình trong khi GUI tiếp tục thu log.

## Chỉnh hệ số và FIS

- **Control.** Đọc hệ số, dừng tự động, nhập giá trị rồi bấm **Gửi thông số**. GUI gửi đồng thời `Kp`, `Kd`, hằng số lọc vận tốc, hai gain chuẩn hóa fuzzy, gain đổi \(u\) sang rad và giới hạn slew. Chờ thông báo STM32 xác nhận. Giá trị có hiệu lực trong RAM. Sau khi reset, board nạp mặc định từ `beam_config.h`.
- **FIS.** Bấm **Chọn dự án Keil**, chọn thư mục chứa `Core/Inc/beam_fis_table.h`. GUI mở `Fuzzy.fis` ở gốc dự án hoặc cho chọn tệp bằng **Mở tệp .fis…**. Chọn `e`, `de` hay `u` để sửa thông số hàm liên thuộc. Bảng luật dùng hàng `e`, cột `de` và ngõ ra Sugeno trong từng ô. Xem trước đường hàm thuộc, rồi bấm **Cập nhật nguồn Keil**. GUI kiểm tra và lưu đồng thời `Fuzzy.fis`, `Core/Inc/beam_fis_table.h`, có bản sao dự phòng. Tiếp theo **Rebuild All**, nạp STM32 và bấm **Đọc STM32** để so mã FIS đã biên dịch với nguồn đang mở.

Tab FIS mở bản ZE hình thang trong `firmware/` khi chưa chọn dự án khác. Để mở thẳng dự án của bạn ở mỗi lần khởi động, chạy `BallBeamGUI('đường dẫn tuyệt đối tới thư mục dự án')`.

## Tích hợp với Keil

Thư mục `firmware/` là bộ nguồn ghép vào project CubeMX/Keil đang chạy trên STM32F407. Nền là `Car_and_Beam_Fuzzy_ZE_Hinh_Thang_STM32F407`. Nếu hiện tại board chạy firmware khác, xác nhận phần cứng, chân IO và giao thức trước khi ghép. Các lệnh ký tự và log tương thích vẫn có thể dùng với firmware cũ. Đọc/ghi gain UART, log từng lần đọc và đối chiếu mã FIS cần firmware GUI.

1. Sao lưu project Keil. Với project đã chạy nhánh ZE hình thang, cập nhật `Core/Src/ball_beam.c`, `Core/Inc/beam_fis_table.h` và `Fuzzy.fis`. Bộ nguồn có thêm `beam.h`, `beam_stiction.h`, `beam_stall.h`, `hcsr04.c` và `mg995.c` tương ứng nếu cần đồng bộ nhánh.
2. Giữ `beam_config.h` đã hiệu chuẩn theo ray, HC-SR04 và servo của nhóm. Bản ZE dùng `BB_KP`, `BB_KD`, `BB_FIS_E_SCALE`, `BB_FIS_DE_SCALE`, `BB_DIRECT_RAD_SCALE`, `BB_FIS_SLEW_RAD_S` và `BB_VEL_FILTER_S` làm tuning ban đầu. Nếu thiếu macro, đối chiếu cấu hình từ project ZE của nhóm trước khi build.
3. Giữ các lời gọi `Beam_Init(...)` và `Beam_Task()` của project. Bật **USART2 global interrupt** trong CubeMX và kiểm tra `USART2_IRQHandler()` gọi `HAL_UART_IRQHandler(&huart2)`. Build C99 trở lên và chọn thư viện C hỗ trợ `strtof`, `snprintf` với `%g`. Rebuild, nạp, kết nối GUI và thử **Đọc STM32** khi hệ đang dừng.

| Lệnh giao thức GUI | Phản hồi |
| --- | --- |
| `@Q;` | `GUI v=1 ...` và `TUNE ...` báo trạng thái, nhịp đo, mã FIS và gain. |
| `@L,1;` / `@L,0;` | `GUI LOG 1` hoặc `GUI LOG 0` cho nhịp từng mẫu hoặc nhịp mặc định. |
| `@T,kp,kd,ke,kde,ku,slew,tau;` | `TUNE ...` sau khi ghi cả nhóm hoặc `GUI ERR ...` khi bị từ chối. |
