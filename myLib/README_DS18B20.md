# DS18B20 đầu dò 1 m + mạch đấu dây: STM32 HAL

Phiên bản 2026-10-05. Mã `DS18B20.h` và `DS18B20.c` nằm trực tiếp trong câu trả lời để sao chép. README hướng dẫn nối dây, cấu hình timer và thử nghiệm; không phải project CubeMX hoàn chỉnh.

## 1. Phạm vi của thư viện

- Một DS18B20 thường trên một chân DAT/DQ.
- Đấu ba dây: VCC, GND, DATA; cấp nguồn riêng 3,3 V.
- Độ phân giải cố định 12 bit, bước số 0,0625 °C.
- GPIO open-drain và timer đếm 1 MHz để tạo khoảng thời gian micro giây.
- Tách bắt đầu chuyển đổi và đọc kết quả, không gọi HAL_Delay(750) trong thư viện.
- Kiểm tra presence, ROM/family, CRC-8, chế độ cấp nguồn, cấu hình và khoảng nhiệt độ.

Thư viện dùng Read ROM/Skip ROM, vì vậy **chỉ nối một cảm biến trên bus này**. Chưa có Search ROM/Match ROM để quản lý nhiều cảm biến. Các hàm giao tiếp GPIO vẫn là bit-bang đồng bộ, không phải driver hoàn toàn bất đồng bộ.

## 2. Mạch “chuyển đổi” trong ảnh làm gì?

Ảnh có đầu terminal vặn vít và ba chân DAT, VCC, GND. Điện trở in `472` tương ứng 4,7 kΩ. Với loại adapter này, chức năng chính là đấu nối đầu dò và cung cấp điện trở kéo lên cho đường DATA. Giao tiếp phía STM32 vẫn là **1-Wire**, không phải I²C, UART hay tín hiệu analog.

Không cần bật I²C cho DS18B20. Không cần thêm điện trở 4,7 kΩ nếu board thực tế đã có điện trở đúng nối giữa DAT và VCC. Có thể kiểm tra bằng đồng hồ khi đã ngắt nguồn và tháo đầu dò nếu chưa chắc mạch đang dùng giống ảnh.

Lưu ý về tài liệu: `ds18b20-par.pdf` mô tả DS18B20-PAR, loại chỉ lấy nguồn ký sinh và có chân NC thay vì VDD. Đầu dò ba dây trong ảnh/tài liệu còn lại được dùng ở chế độ cấp nguồn riêng. Bản mã này dành cho DS18B20 thường; **không hỗ trợ DS18B20-PAR hoặc cấp nguồn ký sinh**. Lệnh Read Power Supply kiểm tra chế độ cấp nguồn của DS18B20 thường, không phải phép nhận dạng chắc chắn mọi biến thể hoặc chip nhái.

## 3. Nối dây

### Đầu dò vào terminal của adapter

Theo sơ đồ đầu dò bạn cung cấp:

| Dây đầu dò | Terminal trên adapter |
| --- | --- |
| Đỏ | VCC |
| Đen | GND |
| Vàng | DAT |

Màu dây phải khớp tài liệu của đầu dò thực tế. Một số đầu dò trên thị trường dùng màu khác; không suy ra chức năng chỉ từ màu nếu khác ảnh.

### Adapter vào STM32

| Chân adapter | STM32 |
| --- | --- |
| VCC | 3,3 V |
| GND | GND |
| DAT | GPIO tự chọn, ví dụ PA0 nếu còn trống |

PA0 chỉ là ví dụ tên GPIO, chưa chỉ định vị trí chân trên header NUCLEO. Xem pinout board và file `.ioc` trước khi cắm. Nếu chọn chân khác, đổi cả PORT và Pin trong code.

Vì pull-up nối DAT lên VCC, dùng VCC = 3,3 V để DAT cũng ở mức 3,3 V. Không cấp adapter 5 V rồi mặc định mọi GPIO STM32 đều chịu được mức kéo lên đó. VCC đầu dò không nối vào nguồn 12 V của motor.

Để DAT ngắn, gọn ở phía board điều khiển; tránh chạy sát dây PWM/nguồn motor. Đầu dò số vẫn có thể lỗi truyền do điện dung dây và nhiễu: CRC giúp phát hiện nhiều lỗi nhưng không thay thế cách đấu dây tốt.

## 4. Cấu trúc thư viện

| Kiểu | Chức năng |
| --- | --- |
| DS18B20_GPIO | Lưu PORT_DS18B20 và Pin_DS18B20 |
| DS18B20_Data | RawTemperature, Temperature_C và 9 byte Scratchpad |
| DS18B20_Handle | Gộp GPIO, dữ liệu, timer, ROM, trạng thái và thời điểm bắt đầu chuyển đổi |
| DS18B20_Status | Trạng thái OK, BUSY và các lỗi |

Ba hàm public:

```c
DS18B20_Status DS18B20_Init(DS18B20_Handle *h,
                           DS18B20_GPIO signal,
                           TIM_HandleTypeDef *htim);
DS18B20_Status DS18B20_StartConversion(DS18B20_Handle *h);
DS18B20_Status DS18B20_ReadTemperature(DS18B20_Handle *h);
```

Các hàm tạo xung, đọc/ghi bit, đọc scratchpad và CRC là `static` trong `.c`. Ứng dụng chỉ cần gọi ba hàm trên. Giữ GPIO ở open-drain: ghi SET là nhả bus để điện trở kéo lên; không dùng push-pull để ép DATA lên cao trong khi cảm biến đang kéo thấp.

## 5. Cấu hình timer trong CubeMX

Chọn **timer riêng chưa dùng**, ví dụ TIM2 nếu đang trống. Không dùng chung timer này với encoder, PWM motor, HAL timebase hay tác vụ khác. Không đổi clock/prescaler/ARR hoặc dừng timer trong lúc thư viện đang giao tiếp.

Thông số:

```text
Clock Source       = Internal Clock
Counter Mode       = Up
Counter Period     = 65535
Counter tick       = 1 MHz (1 tick = 1 micro giây)
Auto-reload preload = Disable
Timer interrupt / DMA: không bật cho thư viện này
```

Công thức:

```text
f_counter = f_TIM_kernel / (Prescaler + 1)
Prescaler = f_TIM_kernel / 1,000,000 - 1
```

Ví dụ có điều kiện:

| Clock kernel timer thực tế | Prescaler |
| --- | --- |
| 72 MHz | 71 |
| 100 MHz | 99 |
| 200 MHz | 199 |
| 240 MHz | 239 |

Không chép Prescaler = 71 từ F103 sang H755 nếu chưa xác nhận clock. Clock CPU không nhất thiết bằng clock timer. Với H7 còn phụ thuộc cây clock và thiết lập timer/APB; đọc clock thực của timer trong cấu hình CubeMX thay vì mặc định nhân đôi APB.

Thư viện kiểm tra counter chạy, count up và ARR = 65535; **không tự suy ra hoặc bảo đảm counter đang chạy đúng 1 MHz**. Việc cấu hình đúng clock là trách nhiệm của project.

Timer được khởi động bằng HAL_TIM_Base_Start trong Init nếu chưa chạy. Nếu đã chạy thì giữ nguyên. Counter chạy tự do; phép trừ 16 bit trong DelayUs xử lý lần tràn tại 65535. Không cần tạo ngắt mỗi micro giây.

## 6. Cấu hình GPIO và project

1. Chọn GPIO còn trống, ví dụ PA0.
2. Cấu hình GPIO Output Open Drain, No Pull; điện trở ngoài nằm trên adapter.
3. Đặt mức ban đầu High (nhả đường DAT).
4. Generate Code để có GPIO clock và các hàm MX_GPIO_Init, MX_TIM2_Init.
5. Tạo `DS18B20.h` trong thư mục include, `DS18B20.c` trong thư mục source; sao chép mã từ câu trả lời.
6. Đảm bảo file `.c` tham gia build và thư mục header có trong include paths.

Init sẽ đặt lại cấu hình chân open-drain, nhưng **không tự bật clock GPIO cho một PORT bất kỳ**. Vì vậy vẫn gọi MX_GPIO_Init trước. Header include main.h để dùng HAL đúng dòng chip (F1/H7...). Khi CubeMX tạo riêng `tim.h`, giữ include đó trong main.c để thấy biến htim2.

Với H755 hai lõi, có thể chạy thử trên CM7. Chỉ một lõi/task sở hữu GPIO và timer này. Giữ nguyên phần khởi động, clock và đồng bộ hai lõi do CubeMX tạo.

## 7. Ví dụ main.c

Trong `USER CODE BEGIN Includes`:

```c
#include "DS18B20.h"
```

Trong `USER CODE BEGIN PV`:

```c
DS18B20_Handle hDS18B20;
volatile DS18B20_Status ds_status;
volatile float temperature_C;
volatile int16_t temperature_raw;
volatile uint32_t ds_sample_count = 0;
volatile uint32_t ds_error_count = 0;
```

Trong `USER CODE BEGIN 2`, sau MX_GPIO_Init và MX_TIM2_Init:

```c
DS18B20_GPIO DS18B20_Signal = {
    .PORT_DS18B20 = GPIOA,
    .Pin_DS18B20 = GPIO_PIN_0
};

ds_status = DS18B20_Init(&hDS18B20, DS18B20_Signal, &htim2);

if (ds_status != DS18B20_OK)
{
    /* Dat breakpoint tai day, xem ds_status. */
    Error_Handler();
}

ds_status = DS18B20_StartConversion(&hDS18B20);
if (ds_status != DS18B20_OK)
{
    Error_Handler();
}
```

Trong vòng `while (1)` của demo:

```c
if (hDS18B20.Converting)
{
    ds_status = DS18B20_ReadTemperature(&hDS18B20);

    if (ds_status == DS18B20_OK)
    {
        temperature_C = hDS18B20.Data.Temperature_C;
        temperature_raw = hDS18B20.Data.RawTemperature;
        ds_sample_count++;
    }
    else if (ds_status != DS18B20_BUSY)
    {
        ds_error_count++;
        /* Du lieu cu khong phai mau moi. */
    }
}
else
{
    ds_status = DS18B20_StartConversion(&hDS18B20);
    if (ds_status != DS18B20_OK)
    {
        ds_error_count++;
    }
}

HAL_Delay(10);
```

Đây là vòng thử độc lập; chưa có chính sách tự phục hồi mọi lỗi phần cứng. Nếu timer dừng, mất cấu hình hoặc lỗi dai dẳng, sửa nguyên nhân rồi gọi Init lại. Không dùng cảm biến đang lỗi làm dữ liệu mới cho thuật toán giám sát.

Không cần HAL_Delay(750) ở đây. Các lần ReadTemperature trong thời gian chưa đủ 750 ms trả BUSY nhanh, không phát lại Convert T. Sau khi đọc xong hoặc gặp lỗi kết thúc lần đo, Converting về 0 và vòng sau có thể bắt đầu lần tiếp.

## 8. Kiểm thử trên board

### Biến xem trên debugger

```text
ds_status
hDS18B20.Initialized
hDS18B20.Converting
hDS18B20.ROM
temperature_C
temperature_raw
ds_sample_count
ds_error_count
```

Các biến hiển thị có `volatile` để tiện quan sát. `volatile` không thay cơ chế đồng bộ giữa task/lõi. Khi dừng tại breakpoint, quá trình đọc có thể không còn theo thời gian thực; nên quan sát ở chế độ chạy khi có thể.

### Trình tự thử

1. Thử riêng STM32 + đầu dò + adapter trước khi chạy motor.
2. Init phải trả OK, Initialized = 1 và ROM[0] = 0x28.
3. Sau lần chuyển đổi đầu, bộ đếm mẫu tăng; nhiệt độ phù hợp môi trường hiện tại. Không lấy một giá trị phòng cố định làm tiêu chuẩn bắt buộc.
4. Giữ đầu kim loại bằng tay, chờ số đo tăng dần; thả ra để quan sát giảm dần. Vỏ kim loại có quán tính nhiệt nên thay đổi không tức thời.
5. So sánh với nhiệt kế tham chiếu nếu cần đánh giá độ chính xác. Không tự ngâm cả board adapter/đầu nối vào nước chỉ vì đầu dò được gọi là chống nước.

Ví dụ phép đổi số: RawTemperature = 401 tương ứng 25,0625 °C; RawTemperature = -1 tương ứng -0,0625 °C. Bước số 0,0625 °C không đồng nghĩa sai số đo chỉ 0,0625 °C.

### Khi gắn lên motor

Cố định đầu dò tiếp xúc với vỏ kim loại động cơ bằng phương pháp dẫn nhiệt phù hợp, cách xa trục quay và các đầu điện. Số đo là nhiệt độ tại vị trí tiếp xúc trên vỏ và có độ trễ nhiệt; không phải đo trực tiếp nhiệt độ dây quấn bên trong. Dùng để theo dõi xu hướng tăng nhiệt kết hợp với dòng, RPM và rung.

Tài liệu đầu dò bạn gửi khuyến nghị giữ phần dây PVC dưới 100 °C, dù IC có dải đo tới 125 °C. Chức năng này không cần thử đầu dò ở nhiệt độ cao để xác nhận hoạt động ban đầu.

## 9. Luồng giao tiếp bên trong

Init:

1. Kiểm tra timer, đặt GPIO open-drain.
2. Reset và kiểm tra xung presence.
3. Read ROM (0x33), đọc 8 byte, kiểm CRC và family 0x28.
4. Skip ROM (0xCC), Read Power Supply (0xB4), yêu cầu cảm biến báo cấp nguồn ngoài.
5. Đọc đủ scratchpad 9 byte, kiểm CRC.
6. Ghi lại TH/TL cũ cùng config 0x7F (12 bit), đọc lại kiểm tra.

Không phát Copy Scratchpad (0x48), nên không ghi EEPROM mỗi lần Init. Cấu hình 12 bit được đặt lại khi khởi tạo. Hai ngưỡng TH/TL được giữ nguyên; thư viện chưa sử dụng chức năng alarm/search.

StartConversion:

1. Reset, Skip ROM, Convert T (0x44).
2. Lưu HAL_GetTick và đánh dấu Converting.

ReadTemperature:

1. Nếu chưa đủ 750 ms: trả BUSY.
2. Sau mốc chờ: đọc trạng thái hoàn thành. Nếu vẫn bận, cho chờ thêm đến mốc 800 ms, rồi báo timeout nếu vẫn bận.
3. Nếu hoàn tất: reset, Skip ROM, Read Scratchpad (0xBE), đọc 9 byte.
4. Kiểm CRC, cấu hình 12 bit và khoảng nhiệt độ; giải mã bù hai rồi chia 16.

Nếu ứng dụng gọi lại sau hơn 800 ms và cảm biến đã hoàn tất thì vẫn đọc bình thường. Timeout chỉ được trả khi cảm biến vẫn báo bận ở lúc kiểm tra đó, không phải vì ứng dụng đọc kết quả chậm.

Mỗi lần thành công mới cập nhật toàn bộ Data. Khi BUSY hoặc lỗi, Data giữ mẫu cũ. Sau Init chưa có mẫu đo mới: không dùng số 0 trong Data để kết luận nhiệt độ là 0 °C.

## 10. Mã lỗi và cách kiểm tra

| Trạng thái | Ý nghĩa / kiểm tra |
| --- | --- |
| DS18B20_OK | Thao tác thành công; với ReadTemperature là có mẫu mới đã qua kiểm tra |
| DS18B20_BUSY | Đang chờ chuyển đổi hoặc Start được gọi khi lần trước còn chạy |
| DS18B20_ERROR_ARGUMENT | Con trỏ/PORT/pin/timer không hợp lệ; pin phải là đúng một bit GPIO |
| DS18B20_ERROR_TIMER | Sai ARR/count mode, không khởi động được, counter không chạy hoặc timer đã dừng |
| DS18B20_ERROR_NO_DEVICE | Không thấy presence; kiểm tra DATA, nguồn, GND và timing |
| DS18B20_ERROR_BUS | DAT bị giữ thấp khi đáng lẽ đã nhả lên cao |
| DS18B20_ERROR_CRC | ROM hoặc scratchpad không qua CRC; kiểm tra dây/pull-up/nhiễu/timer |
| DS18B20_ERROR_DEVICE | ROM family không phải 0x28 |
| DS18B20_ERROR_POWER | DS18B20 báo nguồn ký sinh; kiểm tra dây VCC và đúng loại đầu dò |
| DS18B20_ERROR_DATA | Khung dữ liệu/config không hợp lệ hoặc nhiệt độ ngoài -55…125 °C |
| DS18B20_ERROR_STATE | Chưa Init thành công, hoặc đọc khi chưa StartConversion |
| DS18B20_ERROR_TIMEOUT | Sau thời gian chờ, cảm biến vẫn báo bận |

Giá trị 85 °C là giá trị khởi động của thanh ghi nhiệt độ và cũng có thể là nhiệt độ thật. Mã không loại bỏ mọi mẫu 85 °C; nó yêu cầu bắt đầu/chờ một lần chuyển đổi trước khi đọc. Nếu cứ nhận 85 °C ở nhiệt độ phòng, kiểm tra nguồn và việc chuyển đổi. CRC đúng không chứng minh cảm biến chưa mất nguồn giữa lần đo.

Thư viện không dùng -127 °C làm mã lỗi. Lỗi nằm trong DS18B20_Status; không gán một nhiệt độ giả để báo lỗi.

## 11. Timing và FreeRTOS

Các khoảng trễ danh định của code:

| Pha | Thời gian |
| --- | --- |
| Reset kéo thấp | 500 µs |
| Lấy mẫu presence sau nhả bus | 70 µs |
| Chờ phần high còn lại sau presence | 410 µs |
| Write 1 | Thấp 6 µs, nhả 64 µs |
| Write 0 | Thấp 60 µs, nhả 10 µs |
| Read bit | Thấp 3 µs, nhả 9 µs rồi lấy mẫu; chờ thêm 58 µs |

Thời gian thực còn cộng chi phí gọi hàm HAL, truy cập GPIO/timer và phụ thuộc clock/compiler. Cần kiểm tra tín hiệu DAT bằng oscilloscope/logic analyzer nếu gặp lỗi hoặc khi tích hợp chính thức, đặc biệt phải lấy mẫu read-bit trong cửa sổ timing của datasheet. Kiểm thử giả lập không xác nhận timing điện thực trên F103/H755.

Code lưu và khôi phục PRIMASK để giữ timing: che ngắt cục bộ khoảng 570 µs ở phần reset/presence và khoảng 70 µs cho từng bit, cộng overhead. Không tắt ngắt trong toàn bộ 750 ms chuyển đổi. Đoạn chờ high sau presence cho phép ngắt chạy khi trạng thái trước đó cho phép.

Hệ quả: bản bit-bang này vẫn gây độ trễ ngắt; chưa nên coi nó là driver đáp ứng thời gian thực cho vòng PID nhanh. Trên hệ thống hoàn chỉnh cần đo ảnh hưởng và có thể chuyển sang 1-Wire qua UART/timer/DMA hoặc IC master chuyên dụng.

Với FreeRTOS:

- Gọi trong task, không trong ISR hoặc vùng đang khóa ngắt.
- Chỉ một task sở hữu handle và bus, hoặc dùng mutex bao quanh thao tác giao thức; không để task khác reset bus trong lúc đang chờ chuyển đổi.
- Giữa StartConversion và ReadTemperature, task có thể nhường CPU để các task khác làm việc.
- Dùng delay của RTOS cho vòng task; HAL tick phải tiếp tục chạy cho HAL_GetTick/Init.
- Chọn timer riêng, tránh timer đang làm HAL timebase, encoder hoặc PWM.
- PRIMASK của CM7 không khóa được CM4; không cho hai lõi cùng điều khiển chân hoặc timer này.

Thư viện cần timer chạy liên tục trong suốt giao dịch. Kiểm tra timer tại đầu API không xử lý được mọi trường hợp clock bị dừng hoặc đổi giữa một vòng DelayUs.

## 12. Đã kiểm thử và chưa kiểm thử

Đã biên dịch C11 với `-Wall -Wextra -Werror -Wpedantic`, AddressSanitizer và UndefinedBehaviorSanitizer; LeakSanitizer tắt do môi trường chạy.

Kiểm thử host có mô hình phản hồi 1-Wire và HAL giả lập: chuỗi lệnh, truyền bit LSB trước, ROM/CRC độc lập, kiểm nguồn, ghi/đọc lại config, giữ TH/TL, nhiệt độ âm/dương và biên -55/125 °C, 85 °C hợp lệ, BUSY, timeout, tick/counter tràn, timer lỗi, mất cảm biến, bus thấp, CRC lỗi, khung toàn 0 và giữ nguyên Data khi lỗi. Đã kiểm tra khởi tạo lại khi timer vẫn chạy.

**Chưa build toàn bộ firmware với ARM toolchain và chưa chạy trên board/đầu dò thật.** Mô hình không tái tạo điện dung cáp, thời gian lên mức cao, overhead MCU thực, nhiễu motor hoặc mọi biến thể cảm biến nhái.

## 13. Tài liệu

- Ảnh adapter của bạn: terminal DAT/VCC/GND, điện trở 472.
- `DS18B20-1M_EN_10035575.pdf`: đầu dò 3 dây, kích thước, dải sử dụng và lưu ý dây PVC.
- `DS18B20-1M_EN_10035575.jpg`: màu dây và sơ đồ pull-up 4,7 kΩ.
- `ds18b20-par.pdf`: chỉ để đối chiếu sự khác biệt phiên bản parasite-only; không dùng pin NC của bản PAR để đấu đầu dò 3 dây.
- Datasheet DS18B20 thường, Analog Devices/Maxim Rev. 6: https://www.analog.com/media/en/technical-documentation/data-sheets/DS18B20.pdf
- Giải thích khác nhau DS18B20 / DS18B20-PAR: https://support.analog.com/en-US//knowledgebase/article/000097900

Trong datasheet DS18B20 thường, đọc các phần Pin Description, Powering the DS18B20, Memory, CRC Generation, ROM Commands, Function Commands và 1-Wire Signaling để đối chiếu mã.
