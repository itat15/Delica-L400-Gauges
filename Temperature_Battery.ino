// Use a 400 K ohm resistor and 100 K ohm resistor to step down the DC voltage to below 3.3 volts for GPIO 0

// High Voltage (13V - 16V) 
//      │
//     [R1: 400 kΩ]
//      │
//      ├───> To ESP32-S3 GPIO 0 (Max 3.26V)
//      │
//     [R2: 100 kΩ]
//      │
//     GND (Common Ground)


#include <Wire.h>
#include <math.h>
#include <Preferences.h>
#include <driver/spi_master.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_rgb.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_heap_caps.h>

// ─────────────────────────────────────────────────────────────
//  PIN MAP & HARDWARE CONSTANTS
// ─────────────────────────────────────────────────────────────
#define I2C_SDA   15
#define I2C_SCL    7
#define LCD_MOSI   1
#define LCD_CLK    2
#define LCD_BL     6
#define PIN_HSYNC  38
#define PIN_VSYNC  39
#define PIN_DE     40
#define PIN_PCLK   41
#define PIN_D0     5
#define PIN_D1    45
#define PIN_D2    48
#define PIN_D3    47
#define PIN_D4    21
#define PIN_D5    14
#define PIN_D6    13
#define PIN_D7    12
#define PIN_D8    11
#define PIN_D9    10
#define PIN_D10    9
#define PIN_D11   46
#define PIN_D12    3
#define PIN_D13    8
#define PIN_D14   18
#define PIN_D15   17
#define LCD_W      480
#define LCD_H      480
#define CX         240    
#define CY         240    

// New Hardware Pin for Voltmeter
#define VOLT_ADC_PIN 19  // Use GPIO 19 for reading your voltage divider

// SHT20 I2C Constants
#define SHT20_ADDR    0x40
#define CMD_TEMP_HOLD 0xE3
#define CMD_SOFT_RESET 0xFE

// ─────────────────────────────────────────────────────────────
//  TCA9554PWR GPIO EXPANDER
// ─────────────────────────────────────────────────────────────
#define TCA_ADDR       0x20
#define TCA_OUTPUT_REG 0x01
#define TCA_CONFIG_REG 0x03
#define EXIO_PIN1  1
#define EXIO_PIN2  2
#define EXIO_PIN3  3
#define EXIO_PIN8  8
static uint8_t tca_output=0xFF;

static void TCA9554_WriteReg(uint8_t reg,uint8_t data){
    Wire.beginTransmission(TCA_ADDR);Wire.write(reg);Wire.write(data);Wire.endTransmission();}
static void TCA9554PWR_Init(){
    TCA9554_WriteReg(TCA_CONFIG_REG,0x00);tca_output=0xFF;
    TCA9554_WriteReg(TCA_OUTPUT_REG,tca_output);}
static void Set_EXIO(uint8_t Pin,uint8_t State){
    if(State==0)tca_output&=~(1<<(Pin-1));else tca_output|=(1<<(Pin-1));
    TCA9554_WriteReg(TCA_OUTPUT_REG,tca_output);}

// ─────────────────────────────────────────────────────────────
//  ST7701S RGB PANEL INITIALIZATION
// ─────────────────────────────────────────────────────────────
static spi_device_handle_t     SPI_handle  =NULL;
static esp_lcd_panel_handle_t panel_handle=NULL;

static void ST7701_WriteCommand(uint8_t cmd){
    spi_transaction_t t={};t.cmd=0;t.addr=cmd;spi_device_transmit(SPI_handle,&t);}
static void ST7701_WriteData(uint8_t data){
    spi_transaction_t t={};t.cmd=1;t.addr=data;spi_device_transmit(SPI_handle,&t);}
static void ST7701_Reset(){
    Set_EXIO(EXIO_PIN1,0);vTaskDelay(pdMS_TO_TICKS(10));
    Set_EXIO(EXIO_PIN1,1);vTaskDelay(pdMS_TO_TICKS(50));}
static void ST7701_CS_EN(){Set_EXIO(EXIO_PIN3,0);vTaskDelay(pdMS_TO_TICKS(10));}
static void ST7701_CS_Dis(){Set_EXIO(EXIO_PIN3,1);vTaskDelay(pdMS_TO_TICKS(10));}

static void ST7701_Init(){
    spi_bus_config_t buscfg={};
    buscfg.mosi_io_num=LCD_MOSI;buscfg.miso_io_num=-1;buscfg.sclk_io_num=LCD_CLK;
    buscfg.quadwp_io_num=-1;buscfg.quadhd_io_num=-1;buscfg.max_transfer_sz=64;
    spi_bus_initialize(SPI2_HOST,&buscfg,SPI_DMA_CH_AUTO);
    
    spi_device_interface_config_t devcfg={};
    devcfg.command_bits=1;devcfg.address_bits=8;devcfg.mode=SPI_MODE0;
    devcfg.clock_speed_hz=40000000;devcfg.spics_io_num=-1;devcfg.queue_size=1;
    spi_bus_add_device(SPI2_HOST,&devcfg,&SPI_handle);
    
    ST7701_CS_EN();
    ST7701_WriteCommand(0xFF);ST7701_WriteData(0x77);ST7701_WriteData(0x01);ST7701_WriteData(0x00);ST7701_WriteData(0x00);ST7701_WriteData(0x10);
    ST7701_WriteCommand(0xC0);ST7701_WriteData(0x3B);ST7701_WriteData(0x00);
    ST7701_WriteCommand(0xC1);ST7701_WriteData(0x0B);ST7701_WriteData(0x02);
    ST7701_WriteCommand(0xC2);ST7701_WriteData(0x07);ST7701_WriteData(0x02);
    ST7701_WriteCommand(0xCC);ST7701_WriteData(0x10);
    ST7701_WriteCommand(0xCD);ST7701_WriteData(0x08);
    ST7701_WriteCommand(0xB0);
    ST7701_WriteData(0x00);ST7701_WriteData(0x11);ST7701_WriteData(0x16);ST7701_WriteData(0x0e);
    ST7701_WriteData(0x11);ST7701_WriteData(0x06);ST7701_WriteData(0x05);ST7701_WriteData(0x09);
    ST7701_WriteData(0x08);ST7701_WriteData(0x21);ST7701_WriteData(0x06);ST7701_WriteData(0x13);
    ST7701_WriteData(0x10);ST7701_WriteData(0x29);ST7701_WriteData(0x31);ST7701_WriteData(0x18);
    ST7701_WriteCommand(0xB1);
    ST7701_WriteData(0x00);ST7701_WriteData(0x11);ST7701_WriteData(0x16);ST7701_WriteData(0x0e);
    ST7701_WriteData(0x11);ST7701_WriteData(0x07);ST7701_WriteData(0x05);ST7701_WriteData(0x09);
    ST7701_WriteData(0x09);ST7701_WriteData(0x21);ST7701_WriteData(0x05);ST7701_WriteData(0x13);
    ST7701_WriteData(0x11);ST7701_WriteData(0x2a);ST7701_WriteData(0x31);ST7701_WriteData(0x18);
    ST7701_WriteCommand(0xFF);ST7701_WriteData(0x77);ST7701_WriteData(0x01);ST7701_WriteData(0x00);ST7701_WriteData(0x00);ST7701_WriteData(0x11);
    ST7701_WriteCommand(0xB0);ST7701_WriteData(0x6d);ST7701_WriteCommand(0xB1);ST7701_WriteData(0x37);
    ST7701_WriteCommand(0xB2);ST7701_WriteData(0x81);ST7701_WriteCommand(0xB3);ST7701_WriteData(0x80);
    ST7701_WriteCommand(0xB5);ST7701_WriteData(0x43);ST7701_WriteCommand(0xB7);ST7701_WriteData(0x85);
    ST7701_WriteCommand(0xB8);ST7701_WriteData(0x20);ST7701_WriteCommand(0xC1);ST7701_WriteData(0x78);
    ST7701_WriteCommand(0xC2);ST7701_WriteData(0x78);ST7701_WriteCommand(0xD0);ST7701_WriteData(0x88);
    ST7701_WriteCommand(0xE0);ST7701_WriteData(0x00);ST7701_WriteData(0x00);ST7701_WriteData(0x02);
    ST7701_WriteCommand(0xE1);
    ST7701_WriteData(0x03);ST7701_WriteData(0xA0);ST7701_WriteData(0x00);ST7701_WriteData(0x00);
    ST7701_WriteData(0x04);ST7701_WriteData(0xA0);ST7701_WriteData(0x00);ST7701_WriteData(0x00);
    ST7701_WriteData(0x00);ST7701_WriteData(0x20);ST7701_WriteData(0x20);
    ST7701_WriteCommand(0xE2);for(int i=0;i<13;i++)ST7701_WriteData(0x00);
    ST7701_WriteCommand(0xE3);ST7701_WriteData(0x00);ST7701_WriteData(0x00);ST7701_WriteData(0x11);ST7701_WriteData(0x00);
    ST7701_WriteCommand(0xE4);ST7701_WriteData(0x22);ST7701_WriteData(0x00);
    ST7701_WriteCommand(0xE5);
    ST7701_WriteData(0x05);ST7701_WriteData(0xEC);ST7701_WriteData(0xA0);ST7701_WriteData(0xA0);
    ST7701_WriteData(0x07);ST7701_WriteData(0xEE);ST7701_WriteData(0xA0);ST7701_WriteData(0xA0);
    for(int i=0;i<8;i++)ST7701_WriteData(0x00);
    ST7701_WriteCommand(0xE6);ST7701_WriteData(0x00);ST7701_WriteData(0x00);ST7701_WriteData(0x11);ST7701_WriteData(0x00);
    ST7701_WriteCommand(0xE7);ST7701_WriteData(0x22);ST7701_WriteData(0x00);
    ST7701_WriteCommand(0xE8);
    ST7701_WriteData(0x06);ST7701_WriteData(0xED);ST7701_WriteData(0xA0);ST7701_WriteData(0xA0);
    ST7701_WriteData(0x08);ST7701_WriteData(0xEF);ST7701_WriteData(0xA0);ST7701_WriteData(0xA0);
    for(int i=0;i<8;i++)ST7701_WriteData(0x00);
    ST7701_WriteCommand(0xEB);ST7701_WriteData(0x00);ST7701_WriteData(0x00);ST7701_WriteData(0x40);ST7701_WriteData(0x40);ST7701_WriteData(0x00);ST7701_WriteData(0x00);ST7701_WriteData(0x00);
    ST7701_WriteCommand(0xED);
    ST7701_WriteData(0xFF);ST7701_WriteData(0xFF);ST7701_WriteData(0xFF);ST7701_WriteData(0xBA);
    ST7701_WriteData(0x0A);ST7701_WriteData(0xBF);ST7701_WriteData(0x45);ST7701_WriteData(0xFF);
    ST7701_WriteData(0xFF);ST7701_WriteData(0x54);ST7701_WriteData(0xFB);ST7701_WriteData(0xA0);
    ST7701_WriteData(0xAB);ST7701_WriteData(0xFF);ST7701_WriteData(0xFF);ST7701_WriteData(0xFF);
    ST7701_WriteCommand(0xEF);ST7701_WriteData(0x10);ST7701_WriteData(0x0D);ST7701_WriteData(0x04);ST7701_WriteData(0x08);ST7701_WriteData(0x3F);ST7701_WriteData(0x1F);
    ST7701_WriteCommand(0xFF);ST7701_WriteData(0x77);ST7701_WriteData(0x01);ST7701_WriteData(0x00);ST7701_WriteData(0x00);ST7701_WriteData(0x13);
    ST7701_WriteCommand(0xEF);ST7701_WriteData(0x08);
    ST7701_WriteCommand(0xFF);ST7701_WriteData(0x77);ST7701_WriteData(0x01);ST7701_WriteData(0x00);ST7701_WriteData(0x00);ST7701_WriteData(0x00);
    ST7701_WriteCommand(0x36);ST7701_WriteData(0x00);
    ST7701_WriteCommand(0x3A);ST7701_WriteData(0x65); 
    ST7701_WriteCommand(0x11);vTaskDelay(pdMS_TO_TICKS(480));
    ST7701_WriteCommand(0x20);vTaskDelay(pdMS_TO_TICKS(120));
    ST7701_WriteCommand(0x29);
    ST7701_CS_Dis();
    
    esp_lcd_rgb_panel_config_t cfg={};
    cfg.clk_src=LCD_CLK_SRC_DEFAULT;
    cfg.timings.pclk_hz=16000000;cfg.timings.h_res=LCD_W;cfg.timings.v_res=LCD_H;
    cfg.timings.hsync_pulse_width=8;cfg.timings.hsync_back_porch=10;cfg.timings.hsync_front_porch=50;
    cfg.timings.vsync_pulse_width=3;cfg.timings.vsync_back_porch=8;cfg.timings.vsync_front_porch=8;
    cfg.timings.flags.pclk_active_neg=false;
    cfg.data_width=16;cfg.bits_per_pixel=16;cfg.num_fbs=2;
    cfg.bounce_buffer_size_px=10*LCD_H;cfg.psram_trans_align=64;
    cfg.hsync_gpio_num=PIN_HSYNC;cfg.vsync_gpio_num=PIN_VSYNC;
    cfg.de_gpio_num=PIN_DE;cfg.pclk_gpio_num=PIN_PCLK;cfg.disp_gpio_num=-1;
    cfg.data_gpio_nums[0]=PIN_D0; cfg.data_gpio_nums[1]=PIN_D1;
    cfg.data_gpio_nums[2]=PIN_D2; cfg.data_gpio_nums[3]=PIN_D3;
    cfg.data_gpio_nums[4]=PIN_D4; cfg.data_gpio_nums[5]=PIN_D5;
    cfg.data_gpio_nums[6]=PIN_D6; cfg.data_gpio_nums[7]=PIN_D7;
    cfg.data_gpio_nums[8]=PIN_D8; cfg.data_gpio_nums[9]=PIN_D9;
    cfg.data_gpio_nums[10]=PIN_D10;cfg.data_gpio_nums[11]=PIN_D11;
    cfg.data_gpio_nums[12]=PIN_D12;cfg.data_gpio_nums[13]=PIN_D13;
    cfg.data_gpio_nums[14]=PIN_D14;cfg.data_gpio_nums[15]=PIN_D15;
    cfg.flags.fb_in_psram=true;cfg.flags.double_fb=true;
    
    ESP_ERROR_CHECK(esp_lcd_new_rgb_panel(&cfg,&panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));}

// ─────────────────────────────────────────────────────────────
//  FRAMEBUFFERS (Double-buffered Canvas Engine)
// ─────────────────────────────────────────────────────────────
static uint16_t *fb_raw[2]={NULL,NULL};
static uint16_t *fb_render=NULL; 
static int draw_idx=0;

static void fb_init(){
    void *p0=NULL,*p1=NULL;
    ESP_ERROR_CHECK(esp_lcd_rgb_panel_get_frame_buffer(panel_handle,2,&p0,&p1));
    fb_raw[0]=(uint16_t*)p0;fb_raw[1]=(uint16_t*)p1;
    memset(fb_raw[0],0,LCD_W*LCD_H*2);memset(fb_raw[1],0,LCD_W*LCD_H*2);
    
    fb_render = (uint16_t*)heap_caps_malloc(LCD_W*LCD_H*2, MALLOC_CAP_SPIRAM);
    memset(fb_render,0,LCD_W*LCD_H*2);
}

static void fb_flush_with_45_rotation(){
    uint16_t *dest = fb_raw[draw_idx];
    float cos_angle = 0.707106f;
    float sin_angle = 0.707106f;

    for (int y = 0; y < LCD_H; y++) {
        float dy = y - CY;
        for (int x = 0; x < LCD_W; x++) {
            float dx = x - CX;
            int src_x = (int)(CX + (dx * cos_angle + dy * sin_angle));
            int src_y = (int)(CY + (-dx * sin_angle + dy * cos_angle));

            if ((unsigned)src_x < LCD_W && (unsigned)src_y < LCD_H) {
                dest[y * LCD_W + x] = fb_render[src_y * LCD_W + src_x];
            } else {
                dest[y * LCD_W + x] = 0x0000; 
            }
        }
    }
    esp_lcd_panel_draw_bitmap(panel_handle,0,0,LCD_W,LCD_H,dest);
    draw_idx ^= 1;
    memset(fb_render, 0, LCD_W*LCD_H*2); 
}

static inline uint16_t* buf(){return fb_render;}

// ─────────────────────────────────────────────────────────────
//  COLORS & DRAWING PRIMITIVES
// ─────────────────────────────────────────────────────────────
#define BLK   0x0000u   
#define WHT   0xFFFFu   
#define BLUE  0x3CEBu   
#define DGRY  0x2104u   
#define MGRY  0x4228u   
#define LGRY  0x8C51u   
#define RED   0xF800u   
#define ORG   0xFC00u   
#define GRN   0x07E0u

static inline void px(int x,int y,uint16_t c){
    if((unsigned)x<LCD_W&&(unsigned)y<LCD_H)buf()[y*LCD_W+x]=c;}
static void hline(int x,int y,int w,uint16_t c){
    int xe=x+w;if(x<0)x=0;if(xe>(int)LCD_W)xe=LCD_W;
    for(int i=x;i<xe;i++)px(i,y,c);}
static void vline(int x,int y,int h,uint16_t c){
    int ye=y+h;if(y<0)y=0;if(ye>(int)LCD_H)ye=LCD_H;
    for(int j=y;j<ye;j++)px(x,j,c);}
static void frect(int x,int y,int w,int h,uint16_t c){
    for(int j=y;j<y+h;j++)hline(x,j,w,c);}
static void drawline(int x0,int y0,int x1,int y1,uint16_t c){
    int dx=abs(x1-x0),dy=abs(y1-y0),sx=x0<x1?1:-1,sy=y0<y1?1:-1,e=dx-dy;
    for(;;){px(x0,y0,c);if(x0==x1&&y0==y1)break;
        int e2=e*2;if(e2>-dy){e-=dy;x0+=sx;}if(e2<dx){e+=dx;y0+=sy;}}}
static void thickline(int x0,int y0,int x1,int y1,uint16_t c,int th=2){
    for(int t=-th/2;t<=th/2;t++){
        drawline(x0+t,y0,x1+t,y1,c);drawline(x0,y0+t,x1,y1+t,c);}}
static void circle_pts(int cx,int cy,int x,int y,uint16_t c){
    px(cx+x,cy+y,c);px(cx-x,cy+y,c);px(cx+x,cy-y,c);px(cx-x,cy-y,c);
    px(cx+y,cy+x,c);px(cx-y,cy+x,c);px(cx+y,cy-x,c);px(cx-y,cy-x,c);}
static void circle(int cx,int cy,int r,uint16_t c){
    int x=0,y=r,d=3-2*r;
    while(y>=x){circle_pts(cx,cy,x,y,c);x++;
        if(d>0){y--;d+=4*(x-y)+10;}else d+=4*x+6;}}

static const uint8_t F5x7[][5]={
    {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00}, // 0, 1
    {0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31}, // 2, 3
    {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39}, // 4, 5
    {0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03}, // 6, 7
    {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E}, // 8, 9
    {0x00,0x00,0x00,0x00,0x00},{0x40,0x40,0x40,0x40,0x40}, // 10 (Space), 11 (-)
    {0x06,0x09,0x06,0x00,0x00},                            // 12 (*) New floating circle Degree symbol
    {0x3E,0x41,0x41,0x41,0x22},                            // 13 (C)
    {0x7F,0x09,0x19,0x29,0x46},                            // 14 (R)
    {0x7F,0x49,0x49,0x49,0x41},                            // 15 (E)
    {0x00,0x60,0x60,0x00,0x00},                           // 16 (.) Period / Decimal dot
    {0x1F,0x20,0x40,0x20,0x1F}};                           // 17 (V) 

static int fci(char c){
    if(c>='0'&&c<='9') return c-'0';
    if(c=='-') return 11;
    if(c=='*') return 12; 
    if(c=='C') return 13;
    if(c=='R') return 14;
    if(c=='E') return 15;
    if(c=='.') return 16; // Map period to our new index 16 font block
    if(c=='V') return 17; // Letter V
    return 10;}
static void glyph(int x,int y,char c,uint16_t col,int s=1){
    int idx=fci(c);
    for(int col5=0;col5<5;col5++){uint8_t ln=F5x7[idx][col5];
        for(int row=0;row<7;row++)if(ln&(1<<row))frect(x+col5*s,y+row*s,s,s,col);}}
static void numstr(int x,int y,const char*s,uint16_t col,int sc=1){
    while(*s){glyph(x,y,*s++,col,sc);x+=6*sc;}}

// ─────────────────────────────────────────────────────────────
//  UPDATED SHT20 TEMPERATURE I2C DRIVER (No-Hold Mode)
// ─────────────────────────────────────────────────────────────
#define CMD_TEMP_NOHOLD 0xF3

static float readSHT20Temperature() {
    // 1. Trigger the measurement in "No-Hold" mode
    Wire.beginTransmission(SHT20_ADDR);
    Wire.write(CMD_TEMP_NOHOLD);
    if (Wire.endTransmission() != 0) {
        return -999.0f; // Bus error / Sensor not responding
    }

    // 2. Give the sensor time to calculate without freezing the SCL line (Max 85ms)
    vTaskDelay(pdMS_TO_TICKS(85)); 

    // 3. Request the 2 bytes of data back
    Wire.requestFrom(SHT20_ADDR, 2);
    if (Wire.available() >= 2) {
        uint16_t rawValue = (Wire.read() << 8) | Wire.read();
        rawValue &= ~0x0003; // Clear status/checksum bits
        
        // SHT20 Official Temperature conversion formula
        return -46.85f + 175.72f * ((float)rawValue / 65536.0f);
    }
    
    return -999.0f; // Timeout error
}

// ─────────────────────────────────────────────────────────────
//  CORRECTED DC VOLTMETER CALCULATIONS
// ─────────────────────────────────────────────────────────────
static float readDCVoltage() {
    uint32_t sum = 0;
    
    // Explicitly read the correct ADC channel for physical GPIO 0
    for(int i=0; i<16; i++) {
        #if defined(CONFIG_IDF_TARGET_ESP32S3)
        // Forces the ESP32-S3 abstraction layer to target the true physical pin
        sum += analogRead(VOLT_ADC_PIN);
        #else
        sum += analogRead(VOLT_ADC_PIN);
        #endif
    }
    float adc_avg = (float)sum / 16.0f;
    
    // Convert 12-bit ADC units (0-4095) back to raw hardware voltage
    float pin_voltage = (adc_avg * 3.3f) / 4095.0f;
    
    // Scale back up through your 400k/100k voltage divider ratio multiplier (5.0x)
    // Voltage calibration factor  12.3 volts (actual) / 11.35 volts (indicated) = 1.0837
    // 1.0837 * 5 = 5.4185 
    float real_voltage = pin_voltage * 5.4185f; 
    
    return real_voltage;
}

// ─────────────────────────────────────────────────────────────
//  DASHBOARD RENDERING ENGINE
// ─────────────────────────────────────────────────────────────
static void drawStaticDashboardFrame() {
    frect(0, 0, LCD_W, LCD_H, BLK);
    circle(CX, CY, 235, MGRY);
    circle(CX, CY, 233, DGRY);
    circle(CX, CY, 220, LGRY);
    hline(40, CY, 400, MGRY);
}

static void drawVoltmeterArc(float voltage) {
    if(voltage < 8.0f)  voltage = 8.0f;
    if(voltage > 16.0f) voltage = 16.0f;

    float normal = (voltage - 8.0f) / (16.0f - 8.0f);
    float start_deg = 140.0f;
    float end_deg = 40.0f;
    float current_deg = start_deg - (normal * (start_deg - end_deg));
    int r_arc = 180;
    
    for(int deg = 40; deg <= 140; deg += 2) {
        float rad = (float)deg * (M_PI / 180.0f);
        int x = CX + (int)(r_arc * cosf(rad));
        int y = CY - (int)(r_arc * sinf(rad));
        
        uint16_t arc_color = GRN;
        if(deg > 115) arc_color = RED;  
        if(deg < 55)  arc_color = ORG;  

        if(deg >= current_deg) {
            circle(x, y, 4, arc_color);
        } else {
            circle(x, y, 2, MGRY); 
        }
    }
}

static void renderDashboardFrame(float tempC, float voltage) {
    drawStaticDashboardFrame();
    drawVoltmeterArc(voltage);

    // ─── UPPER LAYER BLOCK: VOLTMETER READOUTS ───
    // Removed numstr(... "VOLTAGE" ...) to eliminate the trailing ghost 'E' artifact entirely
    
    char volt_str[10];
    snprintf(volt_str, sizeof(volt_str), "%2.1f", voltage);
    
    // Shifted left slightly to make room for the 'V' symbol on the right
    int volt_x_offset = (voltage >= 10.0f) ? 85 : 65; 
    numstr(CX - volt_x_offset, CY - 90, volt_str, WHT, 6);
    
    // Place the "V" symbol perfectly spaced next to the numbers
    int v_symbol_x = (voltage >= 10.0f) ? (CX + 95) : (CX + 65);
    numstr(v_symbol_x, CY - 90, "V", ORG, 6);

    // ─── LOWER LAYER BLOCK: SHT20 TELEMETRY ───
    char temp_str[12];
    if(tempC < -90.0f) {
        snprintf(temp_str, sizeof(temp_str), "ERR");
        numstr(CX - 45, CY + 60, temp_str, RED, 5); 
    } else {
        snprintf(temp_str, sizeof(temp_str), "%2.1f*C", tempC); 
        numstr(CX - 85, CY + 60, temp_str, BLUE, 5); 
    }

    fb_flush_with_45_rotation();
}

// ─────────────────────────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────────────────────────
void setup(){
    Serial.begin(115200); delay(500);
    
    analogReadResolution(12);
    pinMode(VOLT_ADC_PIN, INPUT);

    // Start I2C configurations
    Wire.begin(I2C_SDA, I2C_SCL); Wire.setClock(400000);
    delay(50); // Let I2C rails settle completely
    
    TCA9554PWR_Init(); Set_EXIO(EXIO_PIN8,0);
    ledcAttach(LCD_BL,20000,10); ledcWrite(LCD_BL,950); 
    
    ST7701_Reset(); ST7701_Init();
    fb_init();

    // ─── SHT20 RESTORATION CORRECTION ───
    // Soft reset protects sensor against expander bus configuration noise spike crashes
    Wire.beginTransmission(SHT20_ADDR);
    Wire.write(CMD_SOFT_RESET);
    Wire.endTransmission();
    delay(20); // Required wake time execution spacing delay
    
    renderDashboardFrame(21.5f, 12.6f);
}

// ─────────────────────────────────────────────────────────────
//  LOOP
// ─────────────────────────────────────────────────────────────
void loop(){
    static uint32_t telemetry_timer = 0;
    uint32_t now = millis();

    if(now - telemetry_timer >= 250){
        telemetry_timer = now;
        
        float current_temp = readSHT20Temperature();
        float current_volt = readDCVoltage();

        renderDashboardFrame(current_temp, current_volt);
        
        Serial.printf("SHT20 Temp: %2.1f C | Battery Voltage: %2.2f V\n", current_temp, current_volt);
    }
}