# Major Project

## Chạy chương trình hiện tại

1. Mở terminal tại thư mục `LineRobot`, kết nối ST-Link và build/nạp preset
   **`robot`** theo lệnh bên dưới. Preset `test-sensor` chỉ dùng kiểm tra cảm biến.
2. Mở UART ở **115200 baud** để theo dõi trạng thái. Sau khi nạp, bấm
   **RESET STM32**, quét cả 5 mắt qua nền trắng và line đen trong **10 giây**,
   rồi chờ `LINE CAL SAVED`. Xe vẫn đứng yên sau khi lưu hiệu chuẩn.
3. **Tắt hẳn nguồn điều khiển**, đặt T3 giữa vạch xuất phát rồi bật nguồn lại.
   Ngắt cả nguồn cấp từ USB/ST-Link nếu chúng còn nuôi STM32. Khi UART báo
   `LINE CAL: LOADED FROM FLASH; ROBOT READY`, xe tự chạy khi thấy line;
   không cần gửi lệnh UART hay bấm nút Start.
4. Xe chạy đến vị trí lấy hàng: tốc độ thường **0.35 m/s**, giảm còn
   **0.10 m/s** từ mốc encoder **1900 mm**, dừng tại **2100 mm** tính từ lúc
   bắt đầu thấy line. Đây là các mốc hiện tại, đã cộng bù đầu dò–khay **100 mm**.
   Khi UART báo `READ_COLOR`, đặt hàng để cảm biến đọc màu. Sau **10 mẫu hợp lệ
   liên tiếp cùng màu**, xe tự chạy tiếp: **đỏ rẽ trái, xanh dương rẽ phải**.
5. Sau nhánh, xe tiếp tục dò line; khi vào vùng kết thúc và cả 5 mắt trắng,
   xe đi thẳng ở **0.10 m/s**. Sau 8 chu kỳ xác nhận, xe tiếp tục đến đủ
   **150 mm từ mẫu trắng đầu tiên** rồi dừng tại `STOP_END`. Để chạy lượt mới
   với hiệu chuẩn đã lưu, tắt nguồn,
   đặt lại xe ở điểm xuất phát rồi bật nguồn. Bấm RESET sẽ vào hiệu chuẩn lại.

## Đọc UART

```bash
ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
python3 -m serial.tools.miniterm /dev/ttyUSB0 115200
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

Build và nạp firmware robot:

```bash
cmake --preset robot && \
cmake --build --preset robot && \
st-flash --reset write build/robot/LineRobot.bin 0x08000000
```

### Hiệu chuẩn cảm biến line

Sau khi nạp firmware robot, đặt 5 mắt TCRT5000 ở độ cao vận hành và bấm
**RESET STM32**. Trong 10 giây LED PC13 nhấp nháy mỗi 250 ms; dịch xe ngang
qua lại để từng mắt nhìn thấy cả nền trắng và vạch đen. Motor giữ dừng.
UART in tiến độ `CAL 1s/10s OK=.../5 WHITE=... BLACK=...` mỗi giây. Khi hiệu chuẩn
thành công, LED sáng liên tục và UART in `CAL DONE OK=5/5 WHITE=... BLACK=...`
cùng `LINE CAL SAVED`.
Robot tiếp tục đứng chờ. Nếu LED tắt và UART báo
`LINE CAL FAILED`, kiểm tra vị trí các mắt rồi bấm RESET để thử lại.

Thời gian hiệu chuẩn là **10 giây** theo `CAL_DURATION_MS` trong
`calibration.c`; thông báo mở đầu và tiến độ `CAL .../10s` cùng ghi 10 giây.
Dùng thông báo lưu thành công để xác nhận hoàn tất.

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
`e3`. Khi bám line thông thường, `omega_ref` bằng 0 cho tới khi có 9 mẫu góc
tiếp tuyến (`N = 8`): khoảng `360 ms` ở tốc độ chạy `0.35 m/s` lý tưởng với
chu kỳ 10 ms (4 tick/mẫu).
Cấu hình hiện tại đặt tốc độ thường **0.35 m/s**, `zeta = 0.69` và
`LYAP_WN_RAD_S = 1.13`. Hệ số giảm ở tốc độ thấp:
`wn = 1.13 * min(1, vRef / 0.25) rad/s`. Mốc `0.25 m/s` này chỉ dùng để tính
gain, không phải tốc độ đặt cho xe. Vì vậy `wn = 1.13 rad/s` khi chạy thường
và trong nhánh ở `0.35 m/s`; `wn = 0.452 rad/s` khi tiếp cận
lấy hàng ở `0.10 m/s`. RPM đặt đi thẳng ở `0.35 m/s` khoảng `84 RPM` mỗi bánh.
Ước lượng `WR` dùng cửa sổ `N = 8`, yaw tối đa `4 rad/s` và giới hạn
`sin(e3*) = 0.99` giữ theo mã hiện tại.

Log thử trước đây cho thấy ước lượng độ cong đổi dấu tới ±2–3 rad/s trên đoạn
thẳng, ngay cả khi sai số vị trí gần 0. Cấu hình hiện tại tính `RAW` theo (6.20)
trên `N = 8` khoảng giữa 9 mẫu, thay cho `N = 5` trong báo cáo. Không còn tầng
lọc thông thấp với tham số `tau`.
Khi có đủ mẫu, `WR` nhận `RAW` rồi được chặn
`|WR| <= 0.99 * vRef / d` để feedforward và `e3*` cùng thỏa điều kiện cân bằng;
trước đây chỉ chặn đối số `asin`, còn `WR` không khả thi vẫn đi vào lệnh yaw.
Dùng cùng `WR` đã giới hạn trong cả (6.37) và (6.38); không có PD dự phòng.
Reset xóa cả `RAW` và `WR`. Cửa sổ dài hơn làm tăng thời gian chờ đủ mẫu sau
reset và cần theo dõi đáp ứng khi vào lại cua R500/R800.

Trước khi đổi yaw sang RPM, giới hạn
`|yaw| <= 2 * min(vRef, vMax - vRef) / b`, với
`vMax = 333 * pi * 0.080 / 60 m/s`. Nhờ đó cả hai bánh chỉ tiến, không vượt
`333 RPM`, và giữ đúng vận tốc trung bình đã chọn. Nếu tốc độ tham chiếu
vượt khả năng cả hai bánh, robot báo lỗi và dừng. Dữ liệu tính toán không
hữu hạn cũng làm robot dừng; bộ ước lượng được reset khi dừng, lỗi, mất line,
mất nhịp, tiếp tục sau đọc màu và đổi hệ quy chiếu tại nhánh.

`fork_navigation.c` chứa nhận diện chạc, chọn cặp mắt theo màu, xác nhận nhánh,
timeout, tốc độ và giới hạn yaw của pha `FORK`; `main.c` chỉ điều phối pha,
motor và thông báo lỗi. Ở điểm rẽ, đặt độ cong khởi tạo
`FORK_INITIAL_CURVATURE_INV_M = 2.00 m⁻¹` (bán kính tham chiếu `0.50 m`),
tương ứng `WR = +0.70 rad/s` cho nhánh đỏ/trái và `−0.70 rad/s` cho nhánh
xanh/phải ở `0.35 m/s`. Chỉ dùng giá trị này khi cửa sổ ước lượng chưa đủ mẫu;
sau đó `WR` chuyển sang giá trị đo theo (6.20). Giới hạn yaw trong nhánh và lúc
chờ đủ mẫu ngay sau bàn giao là `0.60 rad/s`, nên bán kính rẽ theo lệnh không
nhỏ hơn khoảng `0.58 m` tại `0.35 m/s`; luật Lyapunov khi bám line bình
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

UART gửi tối đa một dòng mỗi `100 ms`; mỗi dòng thứ 10 có dữ liệu line hợp
lệ dành cho ADC (`A=... E2=... D=... STATUS`), các dòng còn lại là:

```text
C STATE E2 E3 RAW WR W SET_L,SET_R MEAS_L,MEAS_R
C TO_LOAD 50 0 0 0 211 126,136 125,135
```

Các trường trong dòng `C` thuộc **cùng một mẫu điều khiển**. `E2` theo `0.1 mm`,
`E3` theo `mrad`; `RAW` là ước lượng độ cong thô, `WR` là giá trị sau giới
hạn dùng điều khiển, `W` là yaw sau giới hạn, đều theo `mrad/s`. Hai cặp cuối
là RPM đặt/đo. Ví dụ trên có sai số `5 mm` và yaw
`0.211 rad/s`. `NO LINE` nghĩa là sai số không hợp lệ; các số 0 trong dòng
đó không có nghĩa xe đang nằm giữa line. Không ghép dòng ADC và dòng `C`
kế tiếp thành cùng một mẫu. Các trường điều khiển in số nguyên, chặn hiển
thị ở ±9999; giá trị dùng điều khiển không bị làm tròn theo log. Dòng dưới
80 byte cần dưới `7 ms` truyền ở 115200 baud; vẫn cần đo tổng thời gian vòng
lặp trên MCU và theo dõi lỗi `MISSED TICK`.

Kiểm tra phần mềm trên máy tính (không cần kết nối robot):

```bash
sh Tests/run_host_tests.sh
python3 Tests/simulate_tracking.py
cmake --preset robot && cmake --build --preset robot
cmake --preset test-sensor && cmake --build --preset test-sensor
```

Host test dùng C compiler với kiểm tra undefined behavior, mã Lyapunov/line/PI
thật và I/O mô phỏng để kiểm tra cửa sổ 9 mẫu, dấu yaw, đổi tốc độ, reset,
giới hạn bánh, chu trình lấy hàng/đọc màu, hai nhánh, handoff và dừng cuối line.
Mô phỏng vòng kín dùng mã C thật với nhiễu vị trí ±0.5 mm, lượng tử vị trí
0.5 hoặc 7.5 mm, lượng tử encoder 1320 counts/vòng, trễ bánh bậc nhất
0–200 ms, lệch ban đầu 5–25 mm và chuyển từ thẳng vào cua R500/R800 hai chiều.
Mức 7.5 mm là phép thử với bước nhảy centroid lớn quan sát trong log, chưa
phải mô hình cảm biến đã đo thực nghiệm. Với cấu hình hiện tại
`wn = 1.13 rad/s`, tốc độ thường `0.35 m/s`, `N = 8` và không có lọc `tau`,
mô phỏng giữ phạm vi ±30 mm trong **1059/1080** tình huống ở 0.10/0.25/0.35 m/s.
Riêng `0.35 m/s`: **355/360** đạt. Các trường hợp mất line đều thuộc phép thử
bước nhảy centroid 7.5 mm khi vào cua R500.
Script trả mã lỗi khi có trường hợp mất line; kết quả mô phỏng này không phủ
định kết quả chạy thử trên xe. Các host test về tính toán, giới hạn bánh và FSM đạt.
Mô hình chưa có trượt bánh, phản xạ thực, sai số hình học và nhiễu encoder ngoài
lượng tử hóa; các mốc dừng chưa được xác nhận lại ở tốc độ chạy thường mới.

Build/test không thay thế chạy xe thật: thử thẳng ở tốc độ thấp trước, rồi
cung R500/R800 và nhiệm vụ đầy đủ với cả hai màu. Theo dõi nhiễu `E3/WR`,
bão hòa yaw, khởi động và vào lại đường cong trước khi chỉnh thông số.
Mô hình một line liên tục trong Mục 6.2 không được đảm bảo ở cặp mắt nhánh;
trễ ước lượng, lấy mẫu và bão hòa cũng nằm ngoài bảo đảm của chứng minh lý tưởng.

### Rẽ nhánh theo màu hàng

Sau `CARGO RED` hoặc `CARGO BLUE`, robot vào `RUN_TO_FORK` và tiếp tục dò line.
Khi T1/T2 và T4/T5 cùng thấy line đen, còn T3 thấy nền trắng trong 3 chu kỳ
điều khiển liên tiếp, robot nhận diện điểm tách nhánh và vào `FORK`. Không có
mốc encoder hoặc thời gian dự đoán vị trí nhánh.

`CARGO RED` chỉ dùng T4–T5 để lái theo nhánh trái; `CARGO BLUE` chỉ dùng T1–T2
để lái theo nhánh phải. Trong `FORK`, xe chạy cùng tốc độ thường `0.35 m/s` và
giới hạn yaw `0.60 rad/s`. Khi cả hai mắt ở phía không chọn thấy nền trắng, robot chỉ xác
nhận nhánh nếu mắt trong của phía đã chọn (T4 với nhánh đỏ, T2 với nhánh xanh)
hoặc T3 thấy line. Sau 5 chu kỳ liên tiếp, robot vào `RUN_TO_END` và dò line
bằng cả 5 mắt. Nếu line vẫn chỉ ở mắt ngoài T5/T1, xe tiếp tục ở `FORK` để
tránh reset bộ ước lượng và giảm lực rẽ quá sớm.
Nếu mất line phía
đã chọn 3 chu kỳ hoặc không bắt được nhánh trong 12 giây, motor dừng và UART
báo lỗi. UART in `FORK SELECT`, `FORK BRANCH ACQUIRED` (kèm thời gian ở nhánh
và 5 giá trị ADC) và trạng thái
`FORK_RED`/`FORK_BLUE` để đối chiếu. Các ngưỡng đen/trắng chuẩn hóa trong
`Core/Robot/fork_navigation.c` cần kiểm tra trên sa bàn thật.

Trong `RUN_TO_END`, encoder chỉ dùng để chặn nhận nhầm điểm kết thúc trong
1800 mm đầu tiên sau **điểm nhánh đã phát hiện bằng cảm biến**. Sau mốc đó,
khi cả 5 tín hiệu cảm biến đều ở mức trắng chuẩn hóa `≤ 0.20`, robot bắt đầu
đi thẳng ở `0.10 m/s`. Sau 8 chu kỳ trắng liên tiếp, robot chuyển
`END_ADVANCE` và tiếp tục đi thẳng đến khi quãng đường encoder tăng **150 mm
tính từ mẫu trắng đầu tiên**, rồi chuyển `STOP_END` và dừng. Nếu trắng chỉ
thoáng qua, robot quay về dò line bình thường. Nếu chỉ mất line nhưng chưa
đủ 5 mắt trắng, quy tắc dừng cũ sau 8 chu kỳ vẫn được giữ như một cách dừng
an toàn. UART in `END WHITE CONFIRMED`, `STATE END_ADVANCE` và `END BOX STOP`.
Encoder vẫn không quyết định thời điểm bắt đầu hoặc hoàn tất rẽ nhánh.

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
