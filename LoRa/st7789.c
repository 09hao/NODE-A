#include "st7789.h"

extern SPI_HandleTypeDef hspi1;   // SPI1 từ CubeMX

// Macro điều khiển chân
#define ST7789_Select()        HAL_GPIO_WritePin(ST7789_CS_GPIO_Port,  ST7789_CS_Pin,  GPIO_PIN_RESET)
#define ST7789_Unselect()      HAL_GPIO_WritePin(ST7789_CS_GPIO_Port,  ST7789_CS_Pin,  GPIO_PIN_SET)

#define ST7789_DC_Command()    HAL_GPIO_WritePin(ST7789_DC_GPIO_Port,  ST7789_DC_Pin,  GPIO_PIN_RESET)
#define ST7789_DC_Data()       HAL_GPIO_WritePin(ST7789_DC_GPIO_Port,  ST7789_DC_Pin,  GPIO_PIN_SET)

#define ST7789_Reset_Assert()   HAL_GPIO_WritePin(ST7789_RST_GPIO_Port, ST7789_RST_Pin, GPIO_PIN_RESET)
#define ST7789_Reset_Deassert() HAL_GPIO_WritePin(ST7789_RST_GPIO_Port, ST7789_RST_Pin, GPIO_PIN_SET)

// Các lệnh cơ bản
#define ST7789_SWRESET   0x01
#define ST7789_SLPOUT    0x11
#define ST7789_COLMOD    0x3A
#define ST7789_MADCTL    0x36
#define ST7789_CASET     0x2A
#define ST7789_RASET     0x2B
#define ST7789_INVON     0x21
#define ST7789_NORON     0x13
#define ST7789_DISPON    0x29

static void ST7789_WriteCommand(uint8_t cmd)
{
    ST7789_Select();
    ST7789_DC_Command();
    HAL_SPI_Transmit(&hspi1, &cmd, 1, HAL_MAX_DELAY);
    ST7789_Unselect();
}

static void ST7789_WriteData(uint8_t *data, uint16_t size)
{
    ST7789_Select();
    ST7789_DC_Data();
    HAL_SPI_Transmit(&hspi1, data, size, HAL_MAX_DELAY);
    ST7789_Unselect();
}

static void ST7789_SetAddressWindow(uint16_t x0, uint16_t y0,
                                    uint16_t x1, uint16_t y1)
{
    uint8_t data[4];

    // Cột
    ST7789_WriteCommand(ST7789_CASET);
    data[0] = x0 >> 8;
    data[1] = x0 & 0xFF;
    data[2] = x1 >> 8;
    data[3] = x1 & 0xFF;
    ST7789_WriteData(data, 4);

    // Hàng
    ST7789_WriteCommand(ST7789_RASET);
    data[0] = y0 >> 8;
    data[1] = y0 & 0xFF;
    data[2] = y1 >> 8;
    data[3] = y1 & 0xFF;
    ST7789_WriteData(data, 4);

    // Lệnh ghi RAM
    ST7789_WriteCommand(0x2C);
}

void ST7789_Init(void)
{
    // Reset cứng
    ST7789_Reset_Assert();
    HAL_Delay(20);
    ST7789_Reset_Deassert();
    HAL_Delay(20);

    // Reset mềm
    ST7789_WriteCommand(ST7789_SWRESET);
    HAL_Delay(150);

    // Thoát sleep
    ST7789_WriteCommand(ST7789_SLPOUT);
    HAL_Delay(120);

    // Định dạng màu: 16-bit/pixel (RGB565)
    uint8_t data = 0x55;
    ST7789_WriteCommand(ST7789_COLMOD);
    ST7789_WriteData(&data, 1);
    HAL_Delay(10);

    // Hướng quét (MADCTL) – tạm để 0x00, sau này muốn xoay sẽ đổi
    data = 0x00;   // portrait, RGB
    ST7789_WriteCommand(ST7789_MADCTL);
    ST7789_WriteData(&data, 1);

    // Inversion ON (thường màn loại này dùng INVON)
    ST7789_WriteCommand(ST7789_INVON);
    HAL_Delay(10);

    // Normal display mode
    ST7789_WriteCommand(ST7789_NORON);
    HAL_Delay(10);

    // Bật hiển thị
    ST7789_WriteCommand(ST7789_DISPON);
    HAL_Delay(100);

    // Fill đen màn hình
    ST7789_FillScreen(COLOR_BLACK);
}

void ST7789_DrawPixel(uint16_t x, uint16_t y, uint16_t color)
{
    if (x >= ST7789_WIDTH || y >= ST7789_HEIGHT) return;

    ST7789_SetAddressWindow(x, y, x, y);

    uint8_t data[2];
    data[0] = color >> 8;
    data[1] = color & 0xFF;

    ST7789_Select();
    ST7789_DC_Data();
    HAL_SPI_Transmit(&hspi1, data, 2, HAL_MAX_DELAY);
    ST7789_Unselect();
}

void ST7789_FillRect(uint16_t x, uint16_t y,
                     uint16_t w, uint16_t h,
                     uint16_t color)
{
    if ((x >= ST7789_WIDTH) || (y >= ST7789_HEIGHT)) return;
    if ((x + w - 1) >= ST7789_WIDTH)  w = ST7789_WIDTH  - x;
    if ((y + h - 1) >= ST7789_HEIGHT) h = ST7789_HEIGHT - y;

    ST7789_SetAddressWindow(x, y, x + w - 1, y + h - 1);

    uint32_t pixels = (uint32_t)w * (uint32_t)h;
    uint8_t data[2];
    data[0] = color >> 8;
    data[1] = color & 0xFF;

    ST7789_Select();
    ST7789_DC_Data();

    for (uint32_t i = 0; i < pixels; i++) {
        HAL_SPI_Transmit(&hspi1, data, 2, HAL_MAX_DELAY);
    }

    ST7789_Unselect();
}

void ST7789_FillScreen(uint16_t color)
{
    ST7789_FillRect(0, 0, ST7789_WIDTH, ST7789_HEIGHT, color);
}

/* ========================================================================== */
/*                       FONT 5x7 ĐƠN GIẢN + TEXT                             */
/* ========================================================================== */

/* Lấy glyph 5x7 dạng 5 cột (bit0: hàng trên cùng) cho 1 ký tự */
static void FONT5x7_GetGlyph(char c, uint8_t out[5])
{
    /* chuyển chữ thường -> HOA để tiết kiệm font */
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');

    /* mặc định: trống */
    out[0] = out[1] = out[2] = out[3] = out[4] = 0x00;

    switch (c) {
    /* chữ số 0..9 */
    case '0': out[0]=0x3E; out[1]=0x51; out[2]=0x49; out[3]=0x45; out[4]=0x3E; break;
    case '1': out[0]=0x00; out[1]=0x42; out[2]=0x7F; out[3]=0x40; out[4]=0x00; break;
    case '2': out[0]=0x42; out[1]=0x61; out[2]=0x51; out[3]=0x49; out[4]=0x46; break;
    case '3': out[0]=0x21; out[1]=0x41; out[2]=0x49; out[3]=0x4D; out[4]=0x33; break;
    case '4': out[0]=0x18; out[1]=0x14; out[2]=0x12; out[3]=0x7F; out[4]=0x10; break;
    case '5': out[0]=0x27; out[1]=0x45; out[2]=0x45; out[3]=0x45; out[4]=0x39; break;
    case '6': out[0]=0x3E; out[1]=0x49; out[2]=0x49; out[3]=0x49; out[4]=0x32; break;
    case '7': out[0]=0x01; out[1]=0x71; out[2]=0x09; out[3]=0x05; out[4]=0x03; break;
    case '8': out[0]=0x36; out[1]=0x49; out[2]=0x49; out[3]=0x49; out[4]=0x36; break;
    case '9': out[0]=0x26; out[1]=0x49; out[2]=0x49; out[3]=0x49; out[4]=0x3E; break;

    /* một số chữ cái cần dùng */
    case 'A': out[0]=0x7E; out[1]=0x09; out[2]=0x09; out[3]=0x09; out[4]=0x7E; break;
		case 'B': out[0]=0x7F; out[1]=0x49; out[2]=0x49; out[3]=0x49; out[4]=0x36; break;
    case 'C': out[0]=0x3E; out[1]=0x41; out[2]=0x41; out[3]=0x41; out[4]=0x22; break;
    case 'D': out[0]=0x7F; out[1]=0x41; out[2]=0x41; out[3]=0x41; out[4]=0x3E; break;
    case 'E': out[0]=0x7F; out[1]=0x49; out[2]=0x49; out[3]=0x49; out[4]=0x49; break;
    case 'F': out[0]=0x7F; out[1]=0x09; out[2]=0x09; out[3]=0x09; out[4]=0x09; break;
    case 'G': out[0]=0x3E; out[1]=0x41; out[2]=0x41; out[3]=0x51; out[4]=0x32; break;
    case 'H': out[0]=0x7F; out[1]=0x08; out[2]=0x08; out[3]=0x08; out[4]=0x7F; break;
    case 'I': out[0]=0x41; out[1]=0x41; out[2]=0x7F; out[3]=0x41; out[4]=0x41; break;
    case 'K': out[0]=0x7F; out[1]=0x08; out[2]=0x14; out[3]=0x22; out[4]=0x41; break;
    case 'L': out[0]=0x7F; out[1]=0x40; out[2]=0x40; out[3]=0x40; out[4]=0x40; break;
    case 'M': out[0]=0x7F; out[1]=0x02; out[2]=0x0C; out[3]=0x02; out[4]=0x7F; break;
    case 'N': out[0]=0x7F; out[1]=0x02; out[2]=0x04; out[3]=0x08; out[4]=0x7F; break;
    case 'O': out[0]=0x3E; out[1]=0x41; out[2]=0x41; out[3]=0x41; out[4]=0x3E; break;
    case 'Q': out[0]=0x3E; out[1]=0x41; out[2]=0x51; out[3]=0x21; out[4]=0x5E; break;
    case 'R': out[0]=0x7F; out[1]=0x09; out[2]=0x19; out[3]=0x29; out[4]=0x46; break;
    case 'S': out[0]=0x46; out[1]=0x49; out[2]=0x49; out[3]=0x49; out[4]=0x31; break;
    case 'T': out[0]=0x01; out[1]=0x01; out[2]=0x7F; out[3]=0x01; out[4]=0x01; break;
    case 'U': out[0]=0x3F; out[1]=0x40; out[2]=0x40; out[3]=0x40; out[4]=0x3F; break;
    case 'V': out[0]=0x1F; out[1]=0x20; out[2]=0x40; out[3]=0x20; out[4]=0x1F; break;
    case 'X': out[0]=0x63; out[1]=0x14; out[2]=0x08; out[3]=0x14; out[4]=0x63; break;
    case 'Y': out[0]=0x03; out[1]=0x04; out[2]=0x78; out[3]=0x04; out[4]=0x03; break;
		case 'P': out[0]=0x7F; out[1]=0x09; out[2]=0x09; out[3]=0x09; out[4]=0x06; break;
		case 'W': out[0]=0x7F; out[1]=0x30; out[2]=0x0C; out[3]=0x30; out[4]=0x7F; break;
		case 'Z': out[0]=0x61; out[1]=0x51; out[2]=0x49; out[3]=0x45; out[4]=0x43; break;

    /* dấu câu hay dùng: space, ., :, !, #, =, + */
    case ' ': out[0]=0x00; out[1]=0x00; out[2]=0x00; out[3]=0x00; out[4]=0x00; break;
    case '.': out[0]=0x00; out[1]=0x00; out[2]=0x60; out[3]=0x00; out[4]=0x00; break;
    case ':': out[0]=0x00; out[1]=0x00; out[2]=0x36; out[3]=0x00; out[4]=0x00; break;
    case '!': out[0]=0x00; out[1]=0x00; out[2]=0x5F; out[3]=0x00; out[4]=0x00; break;
    case '#': out[0]=0x12; out[1]=0x7F; out[2]=0x12; out[3]=0x7F; out[4]=0x12; break;
    case '=': out[0]=0x14; out[1]=0x14; out[2]=0x14; out[3]=0x14; out[4]=0x14; break;
    case '+': out[0]=0x08; out[1]=0x08; out[2]=0x3E; out[3]=0x08; out[4]=0x08; break;
    case '%': out[0]=0x62; out[1]=0x64; out[2]=0x08; out[3]=0x13; out[4]=0x23; break; 
		case '-': out[0]=0x08; out[1]=0x08; out[2]=0x08; out[3]=0x08; out[4]=0x08; break;
		case '\\': out[0]=0x02; out[1]=0x04; out[2]=0x08; out[3]=0x10; out[4]=0x20; break;

    default:
        /* ký tự không có trong font -> để trống */
        break;
    }
}

void ST7789_DrawChar(uint16_t x, uint16_t y, char ch,
                     uint16_t fg, uint16_t bg,
                     uint8_t scale)
{
    if (scale == 0) scale = 1;

    uint8_t glyph[5];
    FONT5x7_GetGlyph(ch, glyph);

    uint16_t w = 6 * scale;          // 5 cột + 1 cột trống
    uint16_t h = 8 * scale;          // 7 hàng + 1 hàng trống

    if (x + w > ST7789_WIDTH || y + h > ST7789_HEIGHT) return;

    // Mở cửa sổ vẽ đúng kích thước 1 ký tự
    ST7789_SetAddressWindow(x, y, x + w - 1, y + h - 1);

    ST7789_Select();
    ST7789_DC_Data();

    // Stream toàn bộ w*h pixel ra SPI trong 1 lần set window
    for (uint8_t row = 0; row < 8; row++) {
        for (uint8_t sy = 0; sy < scale; sy++) {

            for (uint8_t col = 0; col < 6; col++) {
                uint16_t color = bg;

                if (col < 5) {
                    // bit row của cột col
                    if (glyph[col] & (1U << row)) {
                        color = fg;
                    }
                }

                for (uint8_t sx = 0; sx < scale; sx++) {
                    uint8_t d[2];
                    d[0] = color >> 8;
                    d[1] = color & 0xFF;
                    HAL_SPI_Transmit(&hspi1, d, 2, HAL_MAX_DELAY);
                }
            }
        }
    }

    ST7789_Unselect();
}

void ST7789_DrawString(uint16_t x, uint16_t y, const char *str,
                       uint16_t fg, uint16_t bg,
                       uint8_t scale)
{
    uint16_t x0 = x;
    uint16_t char_w = 6 * scale;
    uint16_t char_h = 8 * scale;

    while (*str) {
        char c = *str++;
        if (c == '\n') {
            y += char_h;
            x = x0;
            continue;
        }
        if (x + char_w > ST7789_WIDTH) {
            // xuống dòng nếu vượt màn hình
            y += char_h;
            x = x0;
        }
        if (y + char_h > ST7789_HEIGHT) {
            // hết màn thì dừng
            break;
        }
        ST7789_DrawChar(x, y, c, fg, bg, scale);
        x += char_w;
    }
}
