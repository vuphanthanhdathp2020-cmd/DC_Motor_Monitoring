# Thư viện GY-291 ADXL345 dùng STM32 HAL I²C

## 1. Mục đích và cấu trúc

Thư viện này giữ cách tổ chức `typedef struct` và `Handle` như thư viện DHT11/LED7 của bạn:

- `ADXL345_I2C`: lưu I²C handle và địa chỉ cảm biến.
- `ADXL345_Data`: lưu giá trị thô có dấu và gia tốc X/Y/Z theo đơn vị g.
- `ADXL345_Handle`: gộp kết nối, dữ liệu, cấu hình và trạng thái cảm biến.
- `ADXL345_Init()`: kiểm tra mã chip và cấu hình chế độ đo.
- `ADXL345_ReadID()`: đọc mã chip.
- `ADXL345_ReadData()`: kiểm tra có mẫu mới rồi đọc X/Y/Z.

ADXL345 dùng I²C phần cứng, nên không cần timer tạo delay micro giây hoặc đổi GPIO input/output như DHT11. Các hàm dùng HAL blocking có timeout. Không gọi chúng trong ISR.

Đây là bản kiểm thử cảm biến ban đầu: normal power, full resolution, FIFO bypass và polling. Chưa có FIFO stream, xử lý ngắt, lọc rung, hiệu chuẩn hoặc TinyML. Dữ liệu bao gồm trọng lực.

## 2. Các tệp

- `ADXL345.h`, `ADXL345.c`: thư viện cần đưa vào project.
- `ADXL345_Example.h`, `ADXL345_Example.c`: ví dụ tùy chọn, có biến xem trong debugger.
- `tests/`: kiểm thử trên máy tính với HAL giả lập; **không thêm thư mục này vào project STM32**.

`ADXL345.h` include `main.h` để sử dụng đúng HAL mà CubeMX chọn. Với STM32F103, `main.h` thường include `stm32f1xx_hal.h`; với H755, là `stm32h7xx_hal.h`. Vì vậy không chép cứng header F1 vào project H7. Project phải bật peripheral I²C để có các kiểu và hàm HAL I²C.

## 3. Nối dây I²C

Ví dụ chọn địa chỉ 7 bit `0x53`:

| GY-291 | Kết nối |
| --- | --- |
| Nguồn module | Nguồn 3,3 V vào chân nguồn phù hợp với sơ đồ module |
| GND | GND chung với STM32 |
| SCL | Chân SCL của I²C được chọn trong CubeMX |
| SDA | Chân SDA của cùng I²C |
| CS | Mức cao 3,3 V để chọn I²C |
| SDO / ALT ADDRESS | GND để chọn `0x53` |
| INT1, INT2 | Chưa nối trong ví dụ polling này |

Nếu SDO được kéo lên 3,3 V, đổi địa chỉ thành `ADXL345_ADDRESS_HIGH` (`0x1D`). Không để CS hoặc SDO trôi nổi. Chưa ấn định PB8/PB9 hay số chân header vì phải khớp với board và file `.ioc` thực tế.

SCL và SDA cần điện trở kéo lên mức logic 3,3 V. Kiểm tra module đã có pull-up chưa; với dây ngắn có thể bắt đầu bằng 4,7 kΩ nếu chưa có. Không tự thêm nhiều cặp điện trở song song. IC ADXL345 không phải IC logic 5 V. Các board bán dưới tên GY-291 có thể khác mạch nguồn; phân biệt chân VIN/VCC và 3V3 nếu module có cả hai, và kiểm tra sơ đồ trước khi cấp nguồn.

## 4. Thiết lập CubeMX

1. Bật một I²C, ví dụ I2C1, chế độ I²C, addressing 7 bit.
2. Bắt đầu với bus **100 kHz** và cảm biến **100 Hz**.
3. Chọn đúng chân alternate function SCL/SDA. CubeMX tạo cấu hình GPIO open-drain phù hợp cho dòng STM32.
4. Generate Code; xác nhận có `MX_I2C1_Init()` và biến `hi2c1`.
5. Thêm `.h` vào thư mục include và `.c` vào thư mục source của project đang build. Thư mục include phải nằm trong include paths.

Với project H755 hai lõi, ví dụ có thể đặt trên CM7; bảo đảm I²C do lõi đó quản lý. Giữ nguyên trình tự khởi động và đồng bộ hai lõi do CubeMX tạo.

Theo datasheet, I²C 100 kHz chỉ nên dùng ODR tối đa 200 Hz; I²C 400 kHz tối đa 800 Hz. Thư viện không tự đổi clock I²C và không tự kiểm tra clock đó. Không chọn 400/800 Hz khi vẫn để bus 100 kHz.

## 5. Cách dùng trực tiếp, giống thư viện mẫu

### Trong `main.c`, phần USER CODE Includes

```c
#include "ADXL345.h"
```

### Trong phần USER CODE PV

```c
ADXL345_Handle hADXL345;
ADXL345_Status adxl_status;
```

### Sau `MX_I2C1_Init()`, trong USER CODE 2

```c
ADXL345_I2C ADXL345_Signal = {
    .hi2c = &hi2c1,
    .Address = ADXL345_ADDRESS_LOW
};

adxl_status = ADXL345_Init(&hADXL345,
                          ADXL345_Signal,
                          ADXL345_RANGE_2G,
                          ADXL345_RATE_100HZ);

if (adxl_status != ADXL345_OK) {
    /* Dat breakpoint o day, xem adxl_status va hADXL345.LastHALStatus. */
    Error_Handler();
}
```

### Trong vòng `while (1)`

```c
adxl_status = ADXL345_ReadData(&hADXL345);

if (adxl_status == ADXL345_OK) {
    /* Mau moi hop le: xu ly/luu hADXL345.Data o day. */
    /* hADXL345.Data.RawX, RawY, RawZ: so dem co dau. */
    /* hADXL345.Data.X_g, Y_g, Z_g: gia toc theo g. */
} else if (adxl_status != ADXL345_NO_NEW_DATA) {
    /* Co loi: khong ghi lai Data cu nhu mot mau moi. */
}

HAL_Delay(1);
```

Không khai báo `hi2c1` lần thứ hai nếu CubeMX đã tạo nó. Khi CubeMX tách file peripheral, giữ `#include "i2c.h"` mà CubeMX tạo trong main.c. Cảm biến có thể chưa có dữ liệu ngay khi `Init` trả về: thời gian bắt đầu đo khoảng 11,1 ms ở 100 Hz, và `ReadData` sẽ trả `NO_NEW_DATA` trong lúc chờ.

`HAL_Delay(1)` chỉ tạo khoảng nghỉ cho vòng polling thử nghiệm; nó không định nghĩa tần số lấy mẫu. ODR của ADXL345 mới là tần số tạo mẫu, và mỗi lần gọi chỉ đọc mẫu hiện có. Không gọi `HAL_Delay(100)` nếu muốn thu đủ dữ liệu 100 Hz.

## 6. Ví dụ có sẵn để xem trên debugger

Có thể dùng hai file `ADXL345_Example.*` thay cho các khai báo và lời gọi trực tiếp ở mục 5. Không dùng đồng thời cả hai cách, tránh trùng biến `hADXL345`.

Trong USER CODE Includes:

```c
#include "ADXL345_Example.h"
```

Sau `MX_I2C1_Init()`:

```c
if (ADXL345_Demo_Init(&hi2c1) != ADXL345_OK) {
    Error_Handler();
}
```

Trong `while (1)`:

```c
ADXL345_Demo_Poll();
HAL_Delay(1);
```

Thêm các biến sau vào Live Expressions hoặc Expressions của debugger:

- `hADXL345.DeviceID`: phải là `0xE5` (229 thập phân).
- `adxl_x_g`, `adxl_y_g`, `adxl_z_g`.
- `adxl_raw_x`, `adxl_raw_y`, `adxl_raw_z`.
- `adxl_sample_count`: tăng khi đọc thành công một mẫu mới.
- `adxl_error_count`: tăng khi có lỗi; `NO_NEW_DATA` không tăng biến này.
- `adxl_status`, `hADXL345.LastHALStatus` để tìm lỗi.

Biến `adxl_status` thường xuất hiện `NO_NEW_DATA` vì vòng polling chạy nhanh hơn tốc độ tạo mẫu. Điều đó bình thường nếu bộ đếm mẫu vẫn tăng. Các biến g và raw trong ví dụ có `volatile` để thuận tiện xem qua debugger; đây không phải cơ chế đồng bộ dữ liệu giữa các task/lõi.

## 7. Kết quả kiểm thử phần cứng mong đợi

Khi module đứng yên, tổng hợp ba trục có độ lớn xấp xỉ 1 g. Nếu đặt phẳng và trục Z hướng lên, X/Y thường gần 0 g và Z gần +1 g; lật module thì Z đổi dấu. Chiều trục cụ thể theo ký hiệu trên module/datasheet. Không yêu cầu cả ba trục cùng bằng 0 khi đứng yên, vì cảm biến còn đo trọng lực.

Trong full-resolution, dùng hệ số danh định:

```text
Gia tốc (g) = Raw × 0.0039
Gia tốc (m/s²) = Gia tốc (g) × 9.80665
```

Ví dụ RawZ = 256 tương ứng khoảng 0,9984 g. Hệ số 3,9 mg/LSB là giá trị điển hình; cảm biến thực có offset, sai số độ nhạy và nhiễu, cần hiệu chuẩn nếu muốn đo chính xác. Cách giải mã dùng đủ 16 bit có dấu vì dữ liệu đã được chip mở rộng dấu; không chỉ ghép dữ liệu thành số không dấu.

## 8. Các trạng thái trả về

| Trạng thái | Ý nghĩa / cách xử lý |
| --- | --- |
| `ADXL345_OK` | Thao tác thành công; với ReadData thì đã có mẫu mới |
| `ADXL345_NO_NEW_DATA` | Chưa có mẫu mới, gọi lại sau; không phải lỗi bus |
| `ADXL345_ERROR_ARGUMENT` | Sai con trỏ, địa chỉ, range hoặc rate |
| `ADXL345_ERROR_I2C` | HAL báo lỗi/busy/timeout; xem LastHALStatus và HAL_I2C_GetError(hi2c) |
| `ADXL345_ERROR_DEVICE_ID` | Đọc được bus nhưng mã chip khác 0xE5 |
| `ADXL345_ERROR_NOT_INITIALIZED` | Handle có bus hợp lệ nhưng Init chưa thành công |

Trong cấu hình của bạn, địa chỉ vẫn là `0x53`, **không truyền `0xA6`**: hàm nội bộ đã dịch trái một bit khi gọi HAL. Khi mất dây hoặc không có ACK, kiểm tra nguồn, GND, CS, SDO, pull-up, chân I²C và cấu hình CubeMX.

`Data` chỉ đổi khi ReadData thành công. Sau lỗi, dữ liệu cũ vẫn còn nhưng không phải mẫu mới. Init xóa dữ liệu handle và reset các thanh ghi offset về 0; nếu Init dừng giữa chừng do lỗi I²C thì thiết bị có thể đã nhận một phần cấu hình. Sửa lỗi bus rồi gọi Init lại, không tiếp tục dùng dữ liệu như thể khởi tạo thành công.

## 9. Khi chuyển sang đo rung động cơ / FreeRTOS

Đây là phép đo gia tốc, chưa phải một chỉ số độ rung. Để tính RMS/FFT hoặc làm đầu vào TinyML cần gắn cảm biến chắc, chọn dải đo không bị bão hòa, xác định băng tần cần đo, lấy mẫu đều và xử lý thành phần trọng lực/DC.

Phiên bản hiện tại không đảm bảo thu đủ mọi mẫu: trong FIFO bypass, chương trình đọc chậm có thể bỏ lỡ mẫu. Datasheet Rev. G cũng khuyến nghị FIFO stream hoặc đồng bộ giao dịch theo DATA_READY để tránh đọc bất đồng bộ lúc thanh ghi đang cập nhật. Khi làm thu dữ liệu rung chính thức, nên bổ sung FIFO/DRDY và quản lý bộ đệm/timestamp; tăng ODR một mình chưa đủ.

Nếu dùng FreeRTOS, đặt việc đọc trong task, dùng delay của RTOS cho vòng task và mutex nếu nhiều task cùng dùng một I²C (ví dụ cùng với INA219). Không thực hiện HAL blocking trong callback ngắt. Thư viện không tự cấp mutex và không đồng bộ giữa hai lõi H755.

## 10. Đã kiểm tra gì

Đã biên dịch và chạy kiểm thử C11 với HAL giả lập trên máy tính: địa chỉ 0x53/0x1D, các dải đo và ODR được hỗ trợ, cấu hình thanh ghi, ID sai, tham số sai, dữ liệu âm/dương, đọc 6 byte liên tục, chưa có mẫu mới, lỗi/busy/timeout tại từng bước khởi tạo và đọc dữ liệu. Mẫu cũ không bị thay đổi khi HAL đọc thất bại hoặc chỉ nhận được một phần dữ liệu. Ví dụ debugger cũng được biên dịch và kiểm thử.

Dùng `-Wall -Wextra -Werror -Wpedantic` và AddressSanitizer/UndefinedBehaviorSanitizer. LeakSanitizer tắt vì môi trường chạy không hỗ trợ; thư viện không cấp phát heap. **Chưa build toàn bộ firmware bằng ARM toolchain và chưa chạy trên STM32/GY-291 thật.** Các test không kiểm chứng điện áp, thời gian bus, nhiễu, chất lượng module hoặc tính đúng của cấu hình CubeMX.

Để chạy lại trên Linux với GCC/Clang, từ thư mục này:

```sh
cc -std=c11 -Wall -Wextra -Werror -Wpedantic \
  -fsanitize=address,undefined -g \
  -Itests/mock -I. ADXL345.c ADXL345_Example.c tests/test_adxl345.c \
  -lm -o /tmp/adxl345_host_test
ASAN_OPTIONS=detect_leaks=0 /tmp/adxl345_host_test
```

## 11. Tài liệu để đối chiếu

Nguồn chính: Analog Devices, **ADXL345 Data Sheet, Rev. G**, file `adxl345 (1).pdf` bạn cung cấp. File `ADXL345.PDF` còn lại là Preliminary Technical Data, không được dùng làm bản tham chiếu chính.

- Trang 3–4: độ nhạy và thời gian bắt đầu đo.
- Trang 17: CS/SDO, địa chỉ I²C, giới hạn ODR theo tốc độ bus.
- Trang 23–28: DEVID, BW_RATE, POWER_CTL, INT_SOURCE, DATA_FORMAT, DATAX/Y/Z và FIFO_CTL.
- Trang 30–32: hiệu chuẩn, self-test và lưu ý đọc bất đồng bộ.

Tài liệu chính hãng trực tuyến:

- ADXL345: https://www.analog.com/media/en/technical-documentation/data-sheets/adxl345.pdf
- STM32F1 HAL I²C header: https://github.com/STMicroelectronics/stm32f1xx-hal-driver/blob/master/Inc/stm32f1xx_hal_i2c.h
- STM32H7 HAL I²C driver: https://github.com/STMicroelectronics/stm32h7xx-hal-driver
- STM32H7 HAL user manual UM2217: https://www.st.com/resource/en/user_manual/dm00392525-description-of-stm32h7-hal-and-low-layer-drivers-stmicroelectronics.pdf
