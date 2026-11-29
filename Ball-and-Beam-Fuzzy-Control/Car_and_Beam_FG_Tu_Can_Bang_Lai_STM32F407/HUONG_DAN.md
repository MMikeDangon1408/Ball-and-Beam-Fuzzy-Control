# Fuzzy Car and Beam tự bám lại điểm đặt

Gửi `F` một lần để chạy fuzzy có bù ma sát nghỉ. Gửi `G` một lần để chạy fuzzy có giám sát tiến triển và hỗ trợ lăn. Cả hai tiếp tục xử lý mẫu phản hồi cho đến khi có lệnh đổi chế độ hoặc xảy ra lỗi phản hồi.

## Cài vào Keil

- Nếu đang dùng bản có lệnh `G`, thay `Core/Inc/beam_stiction.h` và `Core/Inc/beam_stall.h`.
- Nếu đang dùng bản chỉ có `F`, chép thêm `Core/Src/ball_beam.c` và dùng `Core/Inc/beam_fis_table.h` tương ứng với `FUzzy_Controller` và `Fuzzy.fis`.
- Dùng `beam_config.h` của project Keil với A/B, xung ngang, hai cặp góc–xung, gain fuzzy và ngưỡng bù đã đo. `simulation/beam_config.h` chứa thông số kiểm thử. Ngưỡng bù `BB_STICTION_POS_DEG` và `BB_STICTION_NEG_DEG` nhận **độ lớn góc tay servo** tính từ ngang. Với quy ước hiện tại, `POS` đưa xe về A, `NEG` đưa xe về B. Giá trị `0.0f` tắt bù theo chiều tương ứng.
- Rebuild và nạp cho STM32.

## Khi xe bị đẩy khỏi đích

Mặc định, firmware về ngang ở pha `H` khi xe gần đứng yên và sai số nằm trong ±4 mm. Giữ các điều kiện đó khoảng 500 ms để xác nhận đã ổn định. Khi xe bị dời ra ngoài ±7 mm với mẫu vị trí hợp lệ, firmware rời `H`, bám lại cùng điểm đặt và cấp lại lượt bù cho lần hồi phục này. Một lần đi ngang qua đích chưa đủ để cấp lại lượt bù.

Ở `F`, bộ phát hiện dùng vị trí lọc trong khoảng chờ thay cho việc đặt lại thời gian mỗi khi vận tốc đo vượt ngưỡng ở một mẫu. Nó vẫn kiểm tra vận tốc tại thời điểm cho phép bù. Từ lúc vừa vào `F`, vùng bù mặc định là ±45 mm quanh đích. Khi hồi phục sau một lần giữ đã xác nhận, `F` cho phép bù cả khi sai số lớn hơn 45 mm nếu xe và đích đều cách hai mốc ít nhất 20 mm. `G` tiếp tục dùng cách tính tiến triển và giới hạn lượt bù của chế độ đó.

## Thử bằng Hercules

1. Gửi `S`, chọn `1`, `2` hoặc `3`. Chờ `ok=1` và gửi `F` một lần. Kiểm tra `RUN FUZZY` và `STICTION ON`.
2. Đợi `stc=H` và xe đứng yên ít nhất 1 giây. Dời xe trên ray hơn 7 mm rồi thả. Thử lần đầu từ khoảng 10 mm và làm ở cả hai phía. Giữ tay bên hông xe để hạn chế che bìa phản xạ.
3. Theo dõi `r_mm`, `x_mm`, `ok`, `pwm_us`, `stc`, `try`. Khi thử `G`, theo dõi `stl`, `reason`, `pulses` trên dòng bổ sung. Chu kỳ log dài có thể bỏ qua những pha ngắn giữa hai bản tin.

| Dấu hiệu | Firmware đang làm gì |
|---|---|
| `stc=H` hoặc `stl=H` | Giữ ngang trong vùng dung sai. |
| `stc=T/W` hoặc `stl=T` | Bám bằng fuzzy. `W` ở `F` đang kiểm tra xem xe đã đứng yên đủ lâu để bù. |
| `stc=B` hoặc `stl=B` | Áp một nhịp bù theo chiều về đích. |
| `stc=R` hoặc `stl=R` | Nhả hoặc hãm sau nhịp bù. |
| `stc=L` hoặc `stl=L` | Chốt và về ngang vì kẹt, hết lượt hoặc chạm giới hạn. Kiểm tra nguyên nhân, sau đó dùng `S` rồi chọn lại chế độ. |
| `mode=M` và `FAULT echo/range` | Lỗi phản hồi đã làm thoát tự động. Kiểm tra echo và vị trí xe. Khi `ok=1` trở lại, gửi `F` hoặc `G` để khởi động lại. |

## Kiểm chứng

Trong thư mục `simulation`, dùng Python 3.10+ và GCC hoặc MinGW-w64.

```sh
python check_firmware.py
python check_return.py
```

Các test chạy mã C qua HAL giả lập. Bài phát lại vị trí kiểm tra sáu lần đẩy luân phiên mỗi chế độ, một mẫu mất echo, nhiễu quanh vị trí cách đích 40 mm, xe lăn chậm, xe bị kẹt thật và hai mẫu mất echo dẫn đến thoát tự động. Mô hình xe và servo cũng kiểm tra từng chế độ sau hai lần dời ngược chiều với biên độ 8 mm ở gain 40°/đơn vị và 20 mm ở gain 10°/đơn vị. Sai số cuối trong các ca đó nằm trong ±5 mm. Các giá trị mô phỏng khác nhau về ma sát, nhiễu và gain có thể khiến xe hết lượt bù trước khi xác lập. Kết quả trên STM32 và trên ray của bạn cần được xác nhận bằng log Hercules.
