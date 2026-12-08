# Line Following Robot

Robot tự hành dùng STM32F103 để bám vạch, dừng tại khu vực lấy hàng, nhận diện màu hàng và chọn nhánh đường tương ứng. Firmware đọc năm mắt TCRT5000, cảm biến màu TCS34725 và encoder hai bánh; dữ liệu chạy được gửi qua UART để ghi và vẽ đồ thị.

## Quy trình hoạt động

1. Hiệu chuẩn năm mắt trên nền trắng và vạch đen, sau đó lưu dữ liệu vào Flash.
2. Khi thấy line, xe tăng tốc và bám vạch. Vị trí line được tính từ tín hiệu năm mắt đã chuẩn hóa; bộ điều khiển Lyapunov tạo lệnh quay, còn hai bộ PI điều khiển tốc độ bánh xe.
3. Tại vùng lấy hàng, xe dừng để đọc màu. Kết quả đỏ hoặc xanh chỉ được chốt sau nhiều mẫu liên tiếp cùng màu.
4. Xe tiếp tục bám line đến ngã rẽ: hàng đỏ chọn nhánh trái, hàng xanh chọn nhánh phải.
5. Sau ngã rẽ, xe bám line tới khu vực kết thúc. Khi mất line và cả năm mắt nhận trắng, xe dừng tạm và tự chạy lại khi tìm thấy line hợp lệ.

## Hệ thống điều khiển

```mermaid
flowchart LR
    S[5 mắt TCRT5000] --> E[Vị trí line e2]
    E --> L[Điều khiển Lyapunov]
    E --> H
    Q[Encoder hai bánh] --> H[Ước lượng hướng e3]
    H --> L
    L --> R[RPM mục tiêu hai bánh]
    R --> P[PI tốc độ]
    P --> M[Động cơ]
    M --> Q
```

| Thành phần | Vai trò |
| --- | --- |
| STM32F103 | Chạy vòng điều khiển và điều phối nhiệm vụ |
| 5 mắt TCRT5000 | Đọc vạch và tính sai số bám line `e2` |
| TCS34725 | Nhận diện hàng đỏ hoặc xanh tại vùng tải |
| Encoder hai bánh | Đo tốc độ, quãng đường và hỗ trợ ước lượng hướng |
| Lyapunov và PI | Tạo lệnh quay và điều khiển tốc độ từng bánh |
| UART | Ghi trạng thái, cảm biến, sai số và RPM để phân tích |

## Cấu trúc dự án

```text
LineRobot/
├── Core/
│   ├── Robot/               # Dò line, hiệu chuẩn, điều khiển, motor, màu, rẽ nhánh
│   └── Src/                 # Khởi tạo và cấu hình phần cứng STM32
├── Tests/                   # Kiểm thử trên máy tính và firmware test-sensor
├── Tools/                   # Ghi UART, xuất CSV và vẽ đồ thị
├── Runs/                    # Dữ liệu và đồ thị các lần chạy
├── CMakePresets.json        # Preset robot và test-sensor
├── CLI.md                   # Lệnh build, nạp, đọc UART và ghi run
└── README.md
```

## Chạy và kiểm thử

Các lệnh xem cổng UART, build và nạp hai loại firmware, ghi run và xuất đồ thị nằm trong [CLI.md](CLI.md). Firmware chính dùng preset `robot`; preset `test-sensor` dùng để kiểm tra cảm biến. Các bài kiểm thử trên máy tính nằm trong `Tests/`.

Cần CMake, Ninja, GNU Arm Embedded Toolchain và ST-Link để build/nạp firmware. Công cụ ghi dữ liệu dùng Python 3 cùng các thư viện trong `Tools/requirements.txt`.

## Dữ liệu chạy thử

`Tools/record_run.py` lưu log UART và các chuỗi `e2`, RPM vào `Runs/`, sau đó xuất đồ thị PNG bằng `Tools/plot_run.py`. Thư mục `Runs/` chứa dữ liệu thực nghiệm của từng lần chạy và không nằm trong mã nguồn firmware.
