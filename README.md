# Major Project

## Chạy chương trình hiện tại

1. Mở terminal tại thư mục `LineRobot`, kết nối ST-Link và build/nạp preset
   **`robot`** theo lệnh bên dưới. Preset `test-sensor` chỉ dùng kiểm tra cảm biến.
2. Mở UART ở **115200 baud** để theo dõi trạng thái. Sau khi nạp, bấm
   **RESET STM32**, giữ cả 5 mắt đứng yên trên nền trắng khoảng **10 giây**;
   khi có `CAL WHITE READY`, chuyển sang mảng đen rộng phủ cả 5 mắt và giữ
   yên khoảng **10 giây** nữa. Chờ `LINE CAL SAVED`; xe vẫn đứng yên.
3. **Tắt hẳn nguồn điều khiển**, đặt T3 giữa vạch xuất phát rồi bật nguồn lại.
   Ngắt cả nguồn cấp từ USB/ST-Link nếu chúng còn nuôi STM32. Khi UART báo
   `LINE CAL: LOADED FROM FLASH; ROBOT READY`, xe tự chạy khi thấy line;
   không cần gửi lệnh UART hay bấm nút Start.
4. Khi thấy line hợp lệ đầu tiên, xe tăng tốc êm từ **0.20 lên 0.35 m/s
   trong 1 giây**, rồi giữ 0.35 m/s đến vị trí lấy hàng; không giảm tốc theo
   quãng đường.
   Khi **S2, S3, S4 cùng thấy đen trong 3 mẫu liên tiếp**, xe dừng tại vạch ngang tải hàng
   (dài **50 mm**, rộng **26 mm**); không dùng mốc encoder để quyết định dừng.
   Khi UART báo `READ_COLOR`, đặt hàng để cảm biến đọc màu. Sau **10 mẫu hợp lệ
   liên tiếp cùng màu**, xe tự chạy tiếp: **đỏ rẽ trái, xanh dương rẽ phải**.
5. Trong mọi pha đang chạy, **cả 5 mắt trắng liên tiếp 5 chu kỳ**
   điều khiển (**10 ms/chu kỳ**) thì xe dừng tạm và vẫn quét cảm biến.
   Đưa xe trở lại line đen hợp lệ thì xe tự bám tiếp, không cần lệnh UART
   hoặc reset. Không chạy thêm một đoạn theo encoder và không có `STOP_END`.
   Để chạy lại nhiệm vụ tải hàng từ đầu với hiệu chuẩn đã lưu, tắt/bật nguồn.
   Bấm RESET sẽ vào hiệu chuẩn lại.

## Luồng nhiệm vụ và điều kiện dừng

1. **Khởi động:** khởi tạo motor/PWM, encoder, ADC, I2C và UART. Motor chưa chạy.
   Nếu thiếu dữ liệu calibration hợp lệ, xe đo hai bề mặt khoảng 10 giây mỗi mặt, lưu
   Flash rồi đứng chờ tắt/bật nguồn. RESET chân buộc calibration lại.
2. **Chờ line đầu tiên (`RUN_TO_LOAD`):** mỗi tick 10 ms đọc encoder và lấy
   36 lượt quét của 5 kênh ADC. Giá trị trung bình dùng cho calib/UART; tín hiệu
   bám line được chuẩn hóa trực tiếp từ tổng 36 mẫu theo thang 0–1000 bằng dữ liệu
   trắng/đen đã lưu.
   Line hợp lệ khi ít nhất một mắt đạt tín hiệu chuẩn hóa 350/1000, hoặc khi
   vạch yếu chỉ xuất hiện ở 1–2 mắt với tín hiệu ≥ 100/1000 và chênh lệch
   với mốc trắng ≥ 100 ADC. Khi chưa có line, xe tiếp tục đọc và chưa phát
   lệnh PWM; mẫu line hợp lệ đầu tiên bắt đầu hành trình.
3. **Bám line:** mỗi mắt đóng góp `max(tín hiệu chuẩn hóa − 50, 0)`;
   tính trung bình trọng số nguyên tại các vị trí −2000, −1000, 0, 1000, 2000
   (mỗi 1000 tương ứng 15 mm) để lấy vị trí line tức thời. Lọc vị trí này bằng
   EMA hệ số 0.55 rồi đổi sang mét để lấy `e2`;
   mẫu đầu tiên sau mất line hoặc đổi giữa 5 mắt và cặp mắt nhánh dùng ngay
   vị trí tức thời. Dùng encoder tích lũy đủ 12 mm thì cập nhật `e3`;
   đủ `N+1` mẫu góc tiếp tuyến (hiện tại `N=1`, tức 2 mẫu) mới có ước lượng
   `omega_R`. Lyapunov tính yaw,
   phân bổ RPM hai bánh, hai PI tính PWM. Trong giây đầu của `RUN_TO_LOAD`,
   tốc độ tham chiếu tăng theo hàm smoothstep từ 0.20 lên 0.35 m/s; thời gian
   chờ line không tính vào giây này. Sau đó tốc độ thường là 0.35 m/s.
4. **Tải hàng (`STOP_LOAD`):** chỉ khi đang `RUN_TO_LOAD`, S2/S3/S4 cùng
   có tín hiệu ≥ 0.50 trong 3 mẫu liên tiếp thì dừng, reset controller. Chờ hai bánh có
   |RPM| < 4.6 trong 10 mẫu và thời gian dừng ít nhất 150 ms rồi đọc màu.
5. **Đọc màu (`READ_COLOR`):** motor giữ dừng, lấy mẫu mỗi 120 ms. Đủ 10
   mẫu hợp lệ liên tiếp cùng đỏ/xanh thì lưu màu, reset controller và
   chuyển `RUN_TO_FORK`. Sau đó không gọi đọc màu hoặc kiểm tra lại vạch tải hàng.
6. **Đến nhánh và rẽ (`RUN_TO_FORK`, `FORK`):** ban đầu bám bằng 5 mắt.
   Cả hai phía ≥ 0.35 và S3 ≤ 0.20 trong 1 mẫu thì vào nhánh. Đỏ chọn
   S4/S5, xanh chọn S1/S2. Khi đã thấy phía chọn, phía đối diện trắng và
   mắt trong hoặc S3 bắt được line trong 1 mẫu thì trở lại 5 mắt,
   chuyển `RUN_TO_END`. Không có timeout tự dừng trong nhánh.
7. **Dừng trắng tạm thời:** áp dụng trong `RUN_TO_LOAD`, `RUN_TO_FORK`,
   `FORK`, `RUN_TO_END`. Cả 5 mắt ≤ 0.20 và không có vạch yếu tập trung ở
   1–2 mắt trong 5 mẫu liên tiếp thì dừng;
   vẫn đọc ADC mỗi tick và tự chạy lại khi nhận line hợp lệ. Không chốt
   trạng thái hoàn tất. Trong lúc tải hàng/đọc màu, xe vẫn giữ dừng để hoàn
   thành việc xác nhận hàng trước khi bám line tiếp.

Trong các pha đang chạy, mất line, lỗi ADC hoặc số điều khiển không hợp lệ
không gọi dừng motor: giữ PWM hợp lệ gần nhất, reset estimator và đọc lại
ở chu kỳ sau. Khi dữ liệu trở lại hợp lệ, tiếp tục tính lệnh bám line mới.
Trễ tick vẫn xử lý mẫu hiện tại bằng thời gian tương ứng số tick đã trôi qua;
mất hẳn tick thì giữ PWM và chờ tick trở lại. Không còn watchdog encoder
500 ms hoặc dừng vì mất line 3 mẫu. Không có mẫu mới thì không thể tính
được một lệnh bám line mới; giữ PWM cũng không bảo đảm xe tự tìm lại line
nếu đã chạy ra ngoài vùng cảm biến.

Các lần dừng chủ động là khởi động/calibration, tải hàng/đọc màu và dừng
trắng tạm thời. Lỗi khởi tạo cảm biến màu tại vị trí tải hàng được tự thử
lại mỗi giây; khi thành công xe tiếp tục đọc màu, không cần reset. Lỗi
khởi tạo motor, ADC hoặc timer vẫn phải được xử lý trước khi xe chạy.

### Đặt lại xe bằng tay sau khi chạy sai line

Khi ra nền trắng đủ 5 mẫu, xe báo `WHITE PAUSE 5/5; WAITING FOR LINE`, dừng
motor nhưng vẫn đọc cảm biến. Đặt lại lên line đen hợp lệ, xe báo
`LINE REACQUIRED; RESUME ALL 5 SENSORS` và tự chạy ở mẫu hợp lệ tiếp theo;
không cần gửi `R`. ADC lỗi hoặc RPM không hợp lệ vẫn được thử lại; không
mở dừng trắng bằng dữ liệu chưa hợp lệ.

Trước khi chạy lại, firmware reset Lyapunov, PI và lịch sử nhánh để không
mang reference cua cũ sang line mới. `RUN_TO_LOAD`, `RUN_TO_FORK` và
`RUN_TO_END` tiếp tục cùng giai đoạn. Nếu dừng trắng lúc đang `FORK`, khi
đặt lại xe chuyển sang `RUN_TO_END` và bám line mới bằng cả 5 mắt; cần đặt
xe lên line của nhánh muốn đi tiếp. Màu hàng đã xác nhận và calibration
vẫn được giữ. Khi xe chạy bình thường qua nhánh, lựa chọn đỏ/trái,
xanh/phải và thuật toán bắt nhánh vẫn hoạt động như trước.
Nếu dừng trắng ở `RUN_TO_LOAD`, lần bắt line lại tăng tốc từ 0.20 m/s.

Dừng trắng chỉ làm tạm ngừng chuyển động; không khởi động lại nhiệm vụ
hoặc đọc lại hàng. Trở lại ngay vạch tải hàng khi chưa lấy hàng vẫn kích
hoạt `STOP_LOAD`. Công cụ ghi UART tiếp tục cùng phiên qua các lần dừng
trắng/chạy lại; dùng Ctrl+C hoặc `--duration` để kết thúc phiên.

## Đọc UART

```bash
ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
python3 -m serial.tools.miniterm /dev/ttyUSB0 115200
```

Phần đọc màu dùng các giao dịch một byte tại từng địa chỉ RGBC `0x14–0x1B`,
đọc cả byte thấp và byte cao thật. Cách này tránh đường đọc nhiều byte gây
lặp byte cuối (ví dụ B thành `0x9797`). Hai lượt đọc phải khớp nhau trước khi
trả mẫu; nếu cảm biến cập nhật dữ liệu giữa hai lượt, firmware thử lại ở lần
đọc tiếp theo. Ngưỡng phân loại đỏ/xanh giữ nguyên. Có thể kiểm thử riêng
driver, gồm mô phỏng lỗi lặp byte và các giá trị 16-bit, bằng:

```bash
bash Tests/run_host_tests.sh --color
```

## Chọn firmware để nạp

Mỗi preset có thư mục build riêng; mã trong `Core/Robot/` không cần sửa.

| Preset | Firmware |
| --- | --- |
| `robot` | Chương trình robot |
| `test-sensor` | Test color và line sensor |

Trong VS Code, chạy **CMake: Select Configure Preset** và chọn `robot`
(hoặc `test-sensor` khi kiểm tra cảm biến), sau đó chạy **CMake: Configure**.
Thông báo "No configure preset is active" nghĩa là chưa chọn preset trong VS Code;
việc chạy `cmake --preset` ở terminal không chọn preset cho extension.

Nếu terminal chưa tìm thấy Ninja hoặc `arm-none-eabi-*`, thêm bộ công cụ STM32 vào PATH:

```bash
export PATH="$HOME/.local/share/stm32cube/bundles/gnu-tools-for-stm32/14.3.1+st.2/bin:$HOME/.local/share/stm32cube/bundles/ninja/1.13.2+st.1/bin:$PATH"
```

```bash
cmake --preset test-sensor && cmake --build --preset test-sensor && st-flash --reset write build/test-sensor/LineRobot.bin 0x08000000
```

Build và nạp firmware robot:

```bash
cmake --preset robot && \
cmake --build --preset robot && \
st-flash --reset write build/robot/LineRobot.bin 0x08000000
```

### Hiệu chuẩn cảm biến line

Sau khi nạp firmware robot, đặt cả 5 mắt TCRT5000 trên nền trắng ở độ cao
vận hành rồi bấm **RESET STM32**. Giữ nguyên vị trí khi LED PC13 nháy chậm.
Khi UART báo `CAL WHITE READY`, đặt một mảng đen rộng dưới cả 5 mắt và giữ
yên khi LED nháy nhanh. Mỗi bề mặt cần 200 mẫu ổn định, cách nhau 50 ms
(khoảng 10 giây); mỗi mẫu là **trung bình 36 lượt quét 5 kênh ADC**. Dao động
từng mắt trong cửa sổ không được vượt 150 ADC và từng mẫu đen phải cao hơn mốc trắng của
cùng mắt ít nhất 25 ADC. Mẫu lỗi làm đếm lại; mỗi pha có hạn 30 giây.
Motor giữ dừng suốt quá trình. UART in `CAL ... STABLE=.../200` mỗi giây;
thành công sẽ có `CAL DONE OK=5/5 WHITE=... BLACK=...` và `LINE CAL SAVED`.
Nếu báo `LINE CAL FAILED`, kiểm tra vị trí các mắt rồi bấm RESET để thử lại.

Sau đó **tắt nguồn điều khiển**, đặt đầu dò vào vạch bắt đầu và bật lại
nguồn điều khiển. Firmware đọc dữ liệu hiệu chuẩn từ hai trang Flash cuối,
rồi bắt đầu dò line. Nguồn điều khiển phải thực sự ngắt điện STM32; USB hoặc
ST-Link còn cấp nguồn sẽ khiến thao tác tắt/bật không khởi động lại MCU.
Bấm RESET sẽ hiệu chuẩn lại. Khi firmware robot thay đổi, dữ liệu cũ không
còn khớp mã firmware và chương trình cũng vào chế độ hiệu chuẩn.

Trên xe này, T1 ở bên phải và T5 ở bên trái theo hướng tiến; đầu dò nằm trước
trục bánh. Khi T1 đọc vạch, bánh trái phải chạy nhanh hơn bánh phải để xe
rẽ sang phải. Khi T5 đọc vạch, xe rẽ sang trái.

### Bộ điều khiển bám line Lyapunov

Vòng ngoài dùng `Core/Robot/lyapunov.c` theo Mục 6.2 của `Report-DACN.docx`;
hai vòng PI tốc độ bánh và FSM nhiệm vụ giữ nguyên. Chu kỳ điều khiển là
`0.01 s`. Hình học dùng chung trong `robot_internal.h`: khoảng cách hai bánh
`b = 0.190 m`, đường kính bánh `0.080 m`, khoảng cách đầu dò đến trục bánh
`d = 0.183 m`. Encoder vẫn dùng `1320 counts/vòng`.

Sai số `e2 > 0` nghĩa là line bên trái; yaw dương làm bánh phải nhanh hơn.
Bộ ước lượng dùng RPM **đo từ encoder**, tích lũy đủ `12 mm` mới cập nhật
`e3`. Khi bám line thông thường, `omega_ref` bằng 0 cho tới khi có `N+1`
mẫu góc tiếp tuyến. Cấu hình đang dùng `N = 1`, tức 2 mẫu; trước đó dùng
`N = 8`. Chu kỳ 10 ms, tốc độ 0.35 m/s lý tưởng cho khoảng 4 tick/mẫu e3.
Cấu hình hiện tại đặt tốc độ thường **0.35 m/s**, `zeta = 0.69`,
`LYAP_TP_S = 1.1 s`, `N = 1` và `LYAP_WR_FILTER_TAU_S = 0.2 s` trong
`Core/Robot/lyapunov.c`. Tần số tự nhiên được tính
tự động theo Mục 6.2.5: `wn = pi / (Tp * sqrt(1 - zeta^2))`,
cho `wn ≈ 3.946 rad/s`, không phụ thuộc vận tốc xe.
Chỉnh thời gian đạt đỉnh bằng `LYAP_TP_S > 0`.
Gain được tính theo `k1 = wn^2 / vRef^2`, `k2 = 2*zeta*wn`;
`vRef` vẫn có giới hạn dưới `0.05 m/s` để tránh chia cho 0.
RPM đặt đi thẳng ở `0.35 m/s` khoảng `84 RPM` mỗi bánh.
Ước lượng `WR` dùng cửa sổ `N = 1`, yaw tối đa `4 rad/s` và giới hạn
`sin(e3*) = 0.99` giữ theo mã hiện tại.

Log thử trước đây cho thấy ước lượng độ cong đổi dấu tới ±2–3 rad/s trên đoạn
thẳng, ngay cả khi sai số vị trí gần 0. Cấu hình hiện tại tính `RAW` theo (6.20)
trên `N = 1` khoảng giữa 2 mẫu, rồi lọc thông thấp bậc nhất theo Mục 6.2.2:
`filtered += (Ts / tau) * (RAW - filtered)`, với `Ts = 0.01 s` và
`LYAP_WR_FILTER_TAU_S = 0.31 s` (hệ số khoảng `0.03226`). Bộ lọc chỉ cập nhật
khi có mẫu `e3` mới và cửa sổ đủ `N+1` mẫu; giữa các mẫu giữ nguyên trạng thái lọc.
Đúng theo công thức báo cáo, `Ts` ở đây là chu kỳ tick, nên do ngưỡng quãng
đường 12 mm, thời gian đáp ứng thực tế dài hơn 0.31 s và phụ thuộc tốc độ xe.
Sau lọc, `WR` được chặn
`|WR| <= 0.99 * vRef / d` để feedforward và `e3*` cùng thỏa điều kiện cân bằng;
trước đây chỉ chặn đối số `asin`, còn `WR` không khả thi vẫn đi vào lệnh yaw.
Dùng cùng `WR` đã giới hạn trong cả (6.37) và (6.38); không có PD dự phòng.
Reset xóa cả `RAW`, trạng thái lọc và `WR`. Cửa sổ dài hơn làm tăng thời gian chờ đủ mẫu sau
reset và cần theo dõi đáp ứng khi vào lại cua R500/R800.

Trước khi đổi yaw sang RPM, giới hạn
`|yaw| <= 2 * min(vRef, vMax - vRef) / b`, với
`vMax = 333 * pi * 0.080 / 60 m/s`. Nhờ đó cả hai bánh chỉ tiến, không vượt
`333 RPM`, và giữ đúng vận tốc trung bình đã chọn. Nếu tốc độ tham chiếu
vượt khả năng cả hai bánh, robot bỏ lệnh mới và giữ PWM trước đó. Dữ liệu tính
toán không hữu hạn cũng không được đưa xuống motor; bộ ước lượng được reset khi dừng, lỗi, mất line,
mất nhịp, tiếp tục sau đọc màu và đổi hệ quy chiếu tại nhánh.

`fork_navigation.c` chứa nhận diện chạc, chọn cặp mắt theo màu, xác nhận nhánh,
tốc độ và giới hạn yaw của pha `FORK`; `main.c` chỉ điều phối pha,
motor và thông báo lỗi. Ở điểm rẽ, đặt độ cong khởi tạo
`FORK_INITIAL_CURVATURE_INV_M = 1.25 m⁻¹` (bán kính tham chiếu `0.80 m`),
tương ứng `WR = +0.4375 rad/s` cho nhánh đỏ/trái và `−0.4375 rad/s` cho nhánh
xanh/phải ở `0.35 m/s`. Chỉ dùng giá trị này khi cửa sổ ước lượng chưa đủ mẫu;
sau đó bộ lọc chuyển dần từ giá trị khởi tạo sang giá trị đo theo (6.20).
Giới hạn yaw trong nhánh và lúc
chờ đủ mẫu ngay sau bàn giao là `1.2 rad/s`, nên bán kính rẽ theo lệnh không
nhỏ hơn khoảng `0.292 m` tại `0.35 m/s`; luật Lyapunov khi bám line bình
thường giữ nguyên.
`RAW` trên UART vẫn là ước lượng đo, nên bằng 0 trong lúc dùng độ cong khởi tạo.
`ForkNavigation_Calculate()` trả thêm `estimatorSampleValid` để phân biệt
sai số đo từ cặp mắt đã chọn với giá trị 0 tổng hợp khi chỉ T3 thấy line.
Trong handoff T3, robot giữ yaw bằng 0 và reset lịch sử mỗi chu kỳ; mẫu thật
tiếp theo khởi tạo lại bộ ước lượng. Khi vào `FORK` và `RUN_TO_END`, lịch sử
cũng được reset để bước nhảy mốc T3 ↔ T4/T2 không bị xem là chuyển động.
Sau khi sang `RUN_TO_END`, độ cong khởi tạo theo màu vẫn được dùng đến khi
cửa sổ mới đủ mẫu, rồi trả về ước lượng bình thường. Không có bộ điều khiển
PD dự phòng.

UART hiển thị bảng mỗi **100 ms**, theo cách chia cột của `Tests/test_sensor.c`:

```text
           |||          TCRT5000        |||                    ROBOT                   |||   ENCODER    |||             TCS34725
------------------------------------------------------------------------------------------------------------------------------------------------
        ms |||   T1   T2   T3   T4   T5 ||| STATE        e2(mm)  e3(rad) omega_R(rad/s) |||  RPM_L  RPM_R |||     R     G     B Clear Color  OK
     27958 ||| 1000 2000 3000 4000 4095 ||| RUN_TO_END   -14.9   +0.125         -0.500 |||     60     75 |||    94   166   187   446 BLUE 10/10
```

- `ms`: thời gian STM32 từ lúc khởi động, dùng khi ghi dữ liệu.
- `T1..T5`: ADC của 5 mắt sau khi lấy trung bình 36 lượt quét, có trong mỗi hàng;
  T1 bên phải, T5 bên trái.
- `STATE`: tên pha `RUN_TO_LOAD`, `STOP_LOAD`, `READ_COLOR`, `RUN_TO_FORK`,
  `FORK`, `RUN_TO_END`; `WAIT_LINE` khi chưa bắt được line đầu tiên,
  `WHITE_PAUSE` khi đã dừng tạm do 5 mắt trắng.
- `e2(mm)`: sai số đã lọc EMA đang dùng để điều khiển, hiển thị theo mm,
  dương về trái, âm về phải. Ví dụ `-14.9` là −14.9 mm. Trong `FORK`, đây
  là sai số do module chọn nhánh cung cấp. Mẫu không hợp lệ hiển thị `---`.
- `e3(rad)`: góc sai số ước lượng, đơn vị radian, hiển thị 3 chữ số thập phân.
- `omega_R(rad/s)`: tốc độ góc tham chiếu đã lọc và giới hạn, đúng giá trị
  bộ điều khiển sử dụng, hiển thị 3 chữ số thập phân. Đây không phải lệnh
  quay cuối cùng của robot. Hai cột lấy từ cùng chu kỳ với `e2`; giữ giá trị
  khởi tạo 0 khi estimator chưa đủ mẫu, và hiển thị `---` khi `e2` không hợp lệ.
- `RPM_L/RPM_R`: tốc độ **đo từ encoder** của bánh trái/phải, cùng chu kỳ
  với `e2`, đơn vị vòng/phút. Giá trị 0 là phép đo đứng yên hợp lệ; `---`
  nghĩa là chưa có phép đo hoặc phép đo không hợp lệ. Đây là RPM đo, không
  phải RPM đặt của controller.
- `R/G/B/Clear`: mẫu màu đọc được gần nhất. Chưa có mẫu hoặc đọc lỗi thì
  hiển thị `---`. Chỉ đọc I2C trong `READ_COLOR`; sau khi xác nhận hàng,
  các cột này giữ mẫu đã lưu để tránh I2C làm gián đoạn bám line.
- `Color`: màu ứng viên khi đang đọc, màu hàng đã xác nhận khi chạy tiếp.
  `OK`: số mẫu xác nhận liên tiếp, tối đa `10/10`.

Trong `STOP_LOAD` và `READ_COLOR`, firmware vẫn quét line để hiển thị
T1..T5, nhưng giữ `e2=---` vì chưa chạy bộ điều khiển bám line. ADC lỗi
hiển thị các mắt bằng `---`; cảnh báo dạng `WARN <lý do>; RETRY` được giới
hạn mỗi giây. Các mốc chuyển pha, dừng trắng và xác nhận màu vẫn được in.
Bảng bỏ các trường PWM, STBY, yaw, e3, omega_R và quãng đường. RPM vẫn
được đo và gửi trong `STOP_LOAD`, `READ_COLOR`, dừng trắng và khi mẫu line
không hợp lệ; thiếu `e2` không làm mất số đo RPM. Một hàng dài tối đa
121 byte. Log runtime và thông báo trạng thái dùng chung FIFO 512 byte,
truyền tối đa 32 byte mỗi lần gọi `Robot_Task` (~2.8 ms tại 115200 baud),
rồi kiểm tra tick điều khiển. Khi FIFO đầy thì bỏ cả thông báo để không
làm hỏng cấu trúc hàng; không thêm delay hoặc đổi thuật toán điều khiển.

### Ghi CSV và vẽ đồ thị

Nạp firmware mới, nối UART3 với máy tính và chạy chương trình nhận trước khi
cho xe chạy. Đóng miniterm/Serial Monitor để giải phóng cổng UART.
Cần `pyserial` và `matplotlib` trong [Tools/requirements.txt](Tools/requirements.txt).
Trên Ubuntu có thể cài bằng `sudo apt install python3-serial python3-matplotlib`.

```bash
python3 Tools/record_run.py --port /dev/ttyUSB0
```

Mỗi lần khởi chạy tiến trình ghi đúng một bộ dữ liệu. Nhấn **Ctrl+C** để kết thúc
và xuất ảnh; chương trình cũng tự kết thúc nếu MCU reset sau khi đã nhận
dữ liệu. Chờ lấy hàng, đọc màu và dừng trắng/chạy lại vẫn nằm trong cùng
bộ dữ liệu. Các thông báo dừng của firmware cũ vẫn được hỗ trợ. Có thể đặt thời gian ghi bằng `--duration 60` (60 giây).
Chạy lại lệnh cho lần đo tiếp theo; số thứ tự tăng từ số lớn nhất đã lưu.

Công cụ `record_run.py` in mọi dòng UART nhận được ra terminal và lưu đầy
đủ vào `Runs/run_N/data.csv`. Mỗi dòng UART tương ứng một hàng CSV; bảng
cảm biến được tách thành các cột:

```text
time_s,mcu_ms,record_type,state,T1,T2,T3,T4,T5,e2_mm,e3_rad,omega_r_rad_s,left_rpm,right_rpm,color_r,color_g,color_b,color_clear,color,color_confirm,uart_line
```

`record_type=sample` là hàng dữ liệu cảm biến; `text` là header, thông báo
chuyển pha/rẽ nhánh, cảnh báo hoặc dòng chưa parse được. Cột `uart_line`
giữ nguyên nội dung dòng UART, gồm cả khoảng trắng và các dấu `|||`.
`color_confirm` giữ số lần xác nhận như `10/10`. Giá trị thiếu `---` được
để trống ở cột số; giá trị đo bằng 0 vẫn được ghi là 0. Dòng thông báo không
có thời gian MCU thì để trống cột thời gian. Dòng trùng và dòng đánh dấu
reset/kết thúc phiên vẫn được lưu trong `data.csv`.

Công cụ cũng đọc bảng `|||` mới, lưu `e2`, `e3_rad` và
`omega_r_rad_s` vào `e2_N.csv` và
RPM trái/phải vào `wheel_speeds_N.csv` với cùng thời gian từ MCU. Khi nhấn
Ctrl+C hoặc hết `--duration`, chương trình tự xuất `e2_N.png` và
`wheel_speeds_N.png`; đồ thị vận tốc có hai đường trái/phải trên cùng hệ
trục. Có thể ghi tự động 60 giây bằng:

```bash
python3 Tools/record_run.py --port /dev/ttyUSB0 --duration 60
```

Các frame `C,...` và bảng bốn nhóm cột cũ vẫn đọc được. Bảng cũ thiếu cột
RPM sẽ để trống các ô vận tốc; chương trình cảnh báo nếu cả phiên không
có số đo RPM. Chờ lấy hàng, đọc màu và dừng trắng vẫn nằm trong cùng
phiên ghi. Dữ liệu thiếu của các lần chạy cũ không thể khôi phục bằng
firmware mới.

Nếu USB-UART ngắt, chương trình giữ cùng bộ CSV, chờ và thử mở lại cổng mỗi
0.5 giây. Dữ liệu nhận lại giữ nguyên khoảng thời gian bị thiếu theo đồng hồ
MCU. Có thể nhấn Ctrl+C để lưu khi đang chờ. Khi tên `ttyUSB0` có thể đổi sau
kết nối lại, dùng đường dẫn ổn định trong `/dev/serial/by-id/` cho `--port`.

Mỗi lần có dữ liệu sẽ tạo **3 CSV và 2 PNG**, ví dụ:

```text
Runs/run_1/
  data.csv             # toàn bộ cột cảm biến và từng dòng UART gốc
  e2_1.csv             # time_s,e2_mm,e3_rad,omega_r_rad_s
  wheel_speeds_1.csv   # time_s,left_rpm,right_rpm
  e2_1.png
  wheel_speeds_1.png
```

Lần tiếp theo là `Runs/run_2/` với hậu tố `_2`, rồi `_3`, ...
Đồ thị vận tốc dùng **một hệ trục**, hai đường bánh trái/phải và đơn vị **rpm**.
Đồ thị e2 dùng đơn vị mm. Các hàng dữ liệu dùng chung thời gian từ MCU, quy về 0 ở mẫu
đầu tiên. Mẫu e2 không hợp lệ để trống và không được vẽ thành sai số 0.
Các khoảng thiếu dữ liệu dài hơn 250 ms được ngắt trên đồ thị.

UART gửi một hàng cảm biến mỗi 100 ms, tương ứng khoảng 10 mẫu/giây.
PI vẫn chạy mỗi 10 ms. Nếu không nhận được hàng bảng mới hoặc frame
`C,...` cũ, chương trình báo lỗi và không tạo ảnh. Có thể đổi nơi lưu bằng
`--output /path/to/output` và baud bằng `--baud 115200`.

Kiểm tra phần mềm trên máy tính (không cần kết nối robot):

```bash
sh Tests/run_host_tests.sh
python3 Tests/simulate_tracking.py
cmake --preset robot && cmake --build --preset robot
cmake --preset test-sensor && cmake --build --preset test-sensor
```

Host test dùng C compiler với kiểm tra undefined behavior, mã Lyapunov/line/PI
thật và I/O mô phỏng để kiểm tra cửa sổ theo cấu hình, đáp ứng lọc `tau = 0.31 s`,
giữ giá trị giữa các mẫu, giảm đỉnh nhiễu, chuyển tiếp độ cong ở nhánh,
dấu yaw, đổi tốc độ, reset,
giới hạn bánh, chu trình lấy hàng/đọc màu, hai nhánh, handoff và dừng cuối line.
Mô phỏng vòng kín dùng mã C thật với nhiễu vị trí ±0.5 mm, lượng tử vị trí
0.5 hoặc 7.5 mm, lượng tử encoder 1320 counts/vòng, trễ bánh bậc nhất
0–200 ms, lệch ban đầu 5–25 mm và chuyển từ thẳng vào cua R500/R800 hai chiều.
Mức 7.5 mm là phép thử với bước nhảy centroid lớn quan sát trong log, chưa
phải mô hình cảm biến đã đo thực nghiệm. Kết quả lịch sử với cấu hình
`wn = 1.13 rad/s`, tốc độ thường `0.35 m/s`, `N = 8` và không có lọc `tau`,
mô phỏng giữ phạm vi ±30 mm trong **1059/1080** tình huống ở 0.10/0.25/0.35 m/s.
Riêng `0.35 m/s`: **355/360** đạt. Các trường hợp mất line đều thuộc phép thử
bước nhảy centroid 7.5 mm khi vào cua R500.
Script trả mã lỗi khi có trường hợp mất line; kết quả mô phỏng này không phủ
định kết quả chạy thử trên xe. Các host test về tính toán, giới hạn bánh và FSM đạt.
So sánh riêng ở cùng `wn = 1.35 rad/s` với 1080 tình huống của script:
trước khi thêm lọc có **1045/1080** giữ trong phạm vi cảm biến; sau khi thêm
`tau = 0.31 s` theo công thức và cách giữ mẫu của báo cáo còn **1006/1080**.
Host test xác nhận giảm đỉnh nhiễu `WR`, nhưng mô phỏng cho thấy số trường hợp
mất line tăng khi vào cua, nên giảm nhiễu chưa đồng nghĩa với bám line tốt hơn.
Mô hình chưa có trượt bánh, phản xạ thực, sai số hình học và nhiễu encoder ngoài
lượng tử hóa; các mốc dừng chưa được xác nhận lại ở tốc độ chạy thường mới.

Build/test không thay thế chạy xe thật: thử thẳng ở tốc độ thấp trước, rồi
cung R500/R800 và nhiệm vụ đầy đủ với cả hai màu. Theo dõi nhiễu `E3/WR`,
bão hòa yaw, khởi động và vào lại đường cong trước khi chỉnh thông số.
Mô hình một line liên tục trong Mục 6.2 không được đảm bảo ở cặp mắt nhánh;
trễ ước lượng, lấy mẫu và bão hòa cũng nằm ngoài bảo đảm của chứng minh lý tưởng.

### Rẽ nhánh theo màu hàng

Sau `CARGO RED` hoặc `CARGO BLUE`, robot vào `RUN_TO_FORK` và tiếp tục dò line.
Khi T1/T2 và T4/T5 cùng thấy line đen, còn T3 thấy nền trắng trong 1 chu kỳ
điều khiển, robot nhận diện điểm tách nhánh và vào `FORK`. Không có
mốc encoder hoặc thời gian dự đoán vị trí nhánh.

`CARGO RED` chỉ dùng T4–T5 để lái theo nhánh trái; `CARGO BLUE` chỉ dùng T1–T2
để lái theo nhánh phải. Trong `FORK`, xe chạy cùng tốc độ thường `0.35 m/s` và
giới hạn yaw `1.2 rad/s`. Khi cả hai mắt ở phía không chọn thấy nền trắng, robot chỉ xác
nhận nhánh nếu mắt trong của phía đã chọn (T4 với nhánh đỏ, T2 với nhánh xanh)
hoặc T3 thấy line. Với cấu hình hiện tại 1 mẫu, robot vào `RUN_TO_END` và dò line
bằng cả 5 mắt. Nếu line vẫn chỉ ở mắt ngoài T5/T1, xe tiếp tục ở `FORK` để
tránh reset bộ ước lượng và giảm lực rẽ quá sớm.
Nếu mất line phía đã chọn, xe giữ PWM trước đó và tiếp tục đọc cặp mắt;
không dừng hoặc khóa lỗi theo thời gian. Mẫu thiếu/trễ ngắt chuỗi xác nhận
nhánh. UART in `FORK SELECT`, `FORK BRANCH ACQUIRED` (kèm thời gian ở nhánh
và 5 giá trị ADC) và trạng thái
`FORK_RED`/`FORK_BLUE` để đối chiếu. Các ngưỡng đen/trắng chuẩn hóa trong
`Core/Robot/fork_navigation.c` cần kiểm tra trên sa bàn thật.

Trong `RUN_TO_LOAD`, robot dừng khi S2, S3, S4 cùng có tín hiệu đen chuẩn
hóa `≥ 0.50` trong **3 mẫu liên tiếp**; S1 và S5 không ảnh hưởng điều kiện này.
Xung đen 1–2 mẫu không gây dừng tải hàng. Mẫu không đủ 3 mắt, trắng toàn bộ,
lỗi ADC hoặc trễ tick đều xóa chuỗi xác nhận. Ba mẫu cách nhau 10 ms; tại
0.35 m/s, từ mẫu đen đầu tiên tới mẫu thứ ba xe đi khoảng 7 mm. Xe không
giảm tốc trước vạch ngang. Sau khi dừng, robot chờ hai bánh ổn định rồi đọc màu.

Khi nhận vạch tải hàng, UART in ngay một hàng `STOP_LOAD` với đúng 5 ADC
gây dừng, không chờ đến lịch in tiếp theo. Khi nạp calibration từ Flash,
UART vẫn in `CAL LOADED ... WHITE=... BLACK=...`. Nếu line thường rộng
26 mm vẫn bị nhận thành vạch tải hàng, đối chiếu hàng `STOP_LOAD` và
`CAL LOADED` để kiểm tra hiệu chuẩn/tín hiệu của các mắt bên. Xác nhận
3 mẫu chỉ lọc xung thoáng qua, không khắc phục sai lệch liên tục.

Trong mọi pha đang chạy, khi cả 5 tín hiệu cảm biến đều ở mức trắng chuẩn
hóa `≤ 0.20` và không có vạch yếu tập trung ở 1–2 mắt trong
**5 chu kỳ điều khiển liên tiếp**, robot dừng tạm và
báo `WHITE PAUSE 5/5; WAITING FOR LINE`. Trong 4 chu kỳ chờ xác nhận, xe
giữ PWM trước đó; không đặt tốc độ tiến thêm hoặc giảm tốc. Một mắt hết
trắng, lỗi đọc ADC hoặc mất nhịp điều khiển sẽ xóa bộ đếm xác nhận. Sau khi
đã dừng trắng, xe vẫn đọc ADC và tự chạy lại khi có line hợp lệ, với lịch
sử điều khiển được reset. Mất line không thỏa điều kiện cả 5 mắt trắng
chỉ giữ PWM và thử đọc lại. Không có chốt dừng cuối đường.
Encoder chỉ phục vụ điều khiển, giám sát chuyển động và log; không dùng để
quyết định vị trí tải hàng, kết thúc hoặc thời điểm bắt đầu/hoàn tất rẽ nhánh.

Build và nạp firmware test sensor:

```bash
cmake --preset test-sensor && \
cmake --build --preset test-sensor && \
st-flash --reset write build/test-sensor/LineRobot.bin 0x08000000
```

Thay `test-sensor` hoặc `robot` trong cả ba lệnh để nạp
firmware tương ứng. Mỗi lần STM32 chỉ chạy một firmware; nạp lại bản `robot`
để quay về chương trình robot.

Nếu UART in `NO LINE` và cả năm ADC gần các giá trị `WHITE` trong dòng
`CAL DONE`, đầu dò đang nhìn nền trắng. Giữ xe đứng yên, đặt T3 lên vạch đen
và kiểm tra T3 tăng gần giá trị `BLACK` của nó, còn các mắt ở nền trắng đọc
gần `WHITE`. Nếu số đọc chập chờn khi xe đứng yên, kiểm tra độ cao đầu dò,
nguồn và GND chung của module TCRT5000, cùng các dây analog vào PA0–PA4.
Nếu UART in `0 0 0 0 0 ... NO LINE`, đo điện áp tại các chân PA0–PA4 khi
đưa cảm biến từ nền trắng sang vạch đen. Nếu điện áp thay đổi nhưng ADC vẫn
bằng 0, nạp `test-sensor` và kiểm tra lại số ADC in qua UART.
