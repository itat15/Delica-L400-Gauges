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

#define TOUCH_ADDR 0x15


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

//  FRAMEBUFFERS (Double-buffered Canvas)

// ─────────────────────────────────────────────────────────────

static uint16_t *fb_raw[2]={NULL,NULL};

static uint16_t *fb_render=NULL;

static int draw_idx=0;


static void fb_init(){

    void *p0=NULL,*p1=NULL;

    ESP_ERROR_CHECK(esp_lcd_rgb_panel_get_frame_buffer(panel_handle,2,&p0,&p1));

    fb_raw[0]=(uint16_t*)p0;fb_raw[1]=(uint16_t*)p1;

    memset(fb_raw[0],0,LCD_W*LCD_H*2);memset(fb_raw[1],0,LCD_W*LCD_H*2);

   

    // Allocate scratch buffer to draw standard layout before 45-degree matrix rotation

    fb_render = (uint16_t*)heap_caps_malloc(LCD_W*LCD_H*2, MALLOC_CAP_SPIRAM);

    memset(fb_render,0,LCD_W*LCD_H*2);

}


// ─────────────────────────────────────────────────────────────

//  HARDWARE INTEGRATION: SCREEN ROTATION GRAPHICS ENGINE

// ─────────────────────────────────────────────────────────────

static void fb_flush_with_45_rotation(){

    uint16_t *dest = fb_raw[draw_idx];

   

    // Hardcoded 45-degree rotation matrix tracking vectors

    // Rotates the drawn horizontal canvas 45-deg Counter-Clockwise to match the 45-deg Clockwise hardware mount

    float cos_angle = 0.707106f;

    float sin_angle = 0.707106f;


    for (int y = 0; y < LCD_H; y++) {

        float dy = y - CY;

        for (int x = 0; x < LCD_W; x++) {

            float dx = x - CX;

           

            // Map rotated panel pixel addresses back to straight frame spaces

            int src_x = (int)(CX + (dx * cos_angle + dy * sin_angle));

            int src_y = (int)(CY + (-dx * sin_angle + dy * cos_angle));


            if ((unsigned)src_x < LCD_W && (unsigned)src_y < LCD_H) {

                dest[y * LCD_W + x] = fb_render[src_y * LCD_W + src_x];

            } else {

                dest[y * LCD_W + x] = 0x0000; // Black out boundary overflow clips

            }

        }

    }


    esp_lcd_panel_draw_bitmap(panel_handle,0,0,LCD_W,LCD_H,dest);

    draw_idx ^= 1;

    memset(fb_render, 0, LCD_W*LCD_H*2); // Clear tracking layer canvas

}


static inline uint16_t* buf(){return fb_render;}


// ─────────────────────────────────────────────────────────────

//  COLORS & DRAWING PRIMITIVES (Working directly in straight canvas space)

// ─────────────────────────────────────────────────────────────

#define BLK   0x0000u  

#define WHT   0xFFFFu  

#define BLUE  0x3CEBu  

#define DGRY  0x2104u  

#define MGRY  0x4228u  

#define LGRY  0x8C51u  

#define RED   0xF800u  

#define ORG   0xFC00u  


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

    {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},

    {0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},

    {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},

    {0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},

    {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},

    {0x00,0x00,0x00,0x00,0x00},{0x40,0x40,0x40,0x40,0x40}};


static int fci(char c){

    if(c>='0'&&c<='9')return c-'0';

    if(c=='-') return 11;

    return 10;}

static void glyph(int x,int y,char c,uint16_t col,int s=1){

    int idx=fci(c);

    for(int col5=0;col5<5;col5++){uint8_t ln=F5x7[idx][col5];

        for(int row=0;row<7;row++)if(ln&(1<<row))frect(x+col5*s,y+row*s,s,s,col);}}

static void numstr(int x,int y,const char*s,uint16_t col,int sc=1){

    while(*s){glyph(x,y,*s++,col,sc);x+=6*sc;}}


// ─────────────────────────────────────────────────────────────

//  QMI8658C IMU

// ─────────────────────────────────────────────────────────────

#define QMI 0x6B


static void qmi_wr(uint8_t r,uint8_t v){

    Wire.beginTransmission(QMI);Wire.write(r);Wire.write(v);Wire.endTransmission();}

static void qmi_init(){

    qmi_wr(0x02,0x40);delay(10);        

    qmi_wr(0x02,0x00);qmi_wr(0x02,0x40);                  

    qmi_wr(0x03,0x23);qmi_wr(0x04,0x53);                  

    qmi_wr(0x08,0x03);delay(50);}

static bool qmi_read6(uint8_t reg,float*x,float*y,float*z,float scale){

    Wire.beginTransmission(QMI);Wire.write(reg);

    if(Wire.endTransmission(false)!=0)return false;

    Wire.requestFrom((uint8_t)QMI,(uint8_t)6);

    if(Wire.available()<6)return false;

    int16_t r[3];

    for(int i=0;i<3;i++){uint8_t lo=Wire.read(),hi=Wire.read();r[i]=(int16_t)((hi<<8)|lo);}

    *x=r[0]*scale;*y=r[1]*scale;*z=r[2]*scale;return true;}

static bool qmi_accel(float&ax,float&ay,float&az){return qmi_read6(0x35,&ax,&ay,&az,1.0f/4096.0f);}

static bool qmi_gyro(float&gx,float&gy,float&gz){return qmi_read6(0x3B,&gx,&gy,&gz,1.0f/64.0f);}


// ─────────────────────────────────────────────────────────────

//  TOUCH SENSOR

// ─────────────────────────────────────────────────────────────

static bool touch_pressed(){

    Wire.beginTransmission(TOUCH_ADDR);Wire.write(0x02);

    if(Wire.endTransmission(false)!=0)return false;

    Wire.requestFrom((uint8_t)TOUCH_ADDR,(uint8_t)1);

    return Wire.available()&&Wire.read()>0;}


// ─────────────────────────────────────────────────────────────

//  STATE STORAGE & CALIBRATION

// ─────────────────────────────────────────────────────────────

static float cf_roll = 0.0f;

static float cf_pitch = 0.0f;

#define FILTER_SAMPLES 5

static int filter_idx = 0;

static bool filter_warmed_up = false;


float apply_dampening(float new_val, float* buffer) {

    if (!filter_warmed_up) {

        for(int i = 0; i < FILTER_SAMPLES; i++) buffer[i] = new_val;

    }

    buffer[filter_idx] = new_val;

    float sum = 0;

    for(int i = 0; i < FILTER_SAMPLES; i++) sum += buffer[i];

    return sum / FILTER_SAMPLES;

}


static Preferences prefs;

static float roll_off=0,pitch_off=0;


static void load_offsets(){

    prefs.begin("incl",true);

    roll_off=prefs.getFloat("ro",0);pitch_off=prefs.getFloat("po",0);

    prefs.end();}

static void save_offsets(float r,float p){

    roll_off=r;pitch_off=p;

    prefs.begin("incl",false);prefs.putFloat("ro",r);prefs.putFloat("po",p);prefs.end();}


#define RING_OUT     235  

#define RING_IN      195  

#define DIAL_R       193  

#define PITCH_PX     4.0f  


// ─────────────────────────────────────────────────────────────

//  DIAL ARTWORK DESIGNERS

// ─────────────────────────────────────────────────────────────

static void drawDynamicHorizonLine(float roll, float pitch, float pitch_offset_deg, int line_w, uint16_t color, bool draw_text, int value) {

    float rad = roll * (float)M_PI / 180.0f;

    float c = cosf(rad);float s = sinf(rad);

    float total_pitch_px = (pitch + pitch_offset_deg) * PITCH_PX;

   

    int lx0 = CX - (int)(total_pitch_px * s);

    int ly0 = CY + (int)(total_pitch_px * c);

    int x0 = lx0 - (int)(line_w * c);

    int y0 = ly0 - (int)(line_w * s);

    int x1 = lx0 + (int)(line_w * c);

    int y1 = ly0 + (int)(line_w * s);


    int steps = line_w * 2;

    for(int i = 0; i <= steps; i++) {

        float t = (float)i / steps;

        int px_x = x0 + (int)((x1 - x0) * t);

        int px_y = y0 + (int)((y1 - y0) * t);

        int dx = px_x - CX; int dy = px_y - CY;

        if(dx*dx + dy*dy <= DIAL_R*DIAL_R) {

            px(px_x, px_y, color); px(px_x, px_y + 1, color);

        }

    }


    if (draw_text && value != 0) {

        char label[4]; snprintf(label, sizeof(label), "%d", abs(value));

        int tx_l = lx0 - (int)((line_w + 22) * c) - 12;

        int ty_l = ly0 - (int)((line_w + 22) * s) - 7;

        if((tx_l-CX)*(tx_l-CX) + (ty_l-CY)*(ty_l-CY) <= DIAL_R*DIAL_R) numstr(tx_l, ty_l, label, color, 2);

        int tx_r = lx0 + (int)((line_w + 8) * c);

        int ty_r = ly0 + (int)((line_w + 8) * s) - 7;

        if((tx_r-CX)*(tx_r-CX) + (ty_r-CY)*(ty_r-CY) <= DIAL_R*DIAL_R) numstr(tx_r, ty_r, label, color, 2);

    }

}


static void drawDynamicBackground(float roll, float pitch) {

    float rad = roll * (float)M_PI / 180.0f;

    float c = cosf(rad); float s = sinf(rad);

    float horizon_displacement = -pitch * PITCH_PX;

    float A = -s; float B = c;

    float C = - (A * (CX - horizon_displacement * s) + B * (CY + horizon_displacement * c));


    for(int y = CY - DIAL_R; y <= CY + DIAL_R; y++) {

        for(int x = CX - DIAL_R; x <= CX + DIAL_R; x++) {

            int dx = x - CX; int dy = y - CY;

            if(dx*dx + dy*dy > DIAL_R*DIAL_R) continue;

            float side = A * x + B * y + C;

            buf()[y * LCD_W + x] = (side < 0) ? BLUE : BLK;

        }

    }

    drawDynamicHorizonLine(roll, pitch, 0, DIAL_R, WHT, false, 0);

    for(int deg = 10; deg <= 40; deg += 10) drawDynamicHorizonLine(roll, pitch, -deg, 24, WHT, true, deg);

    for(int deg = 10; deg <= 40; deg += 10) drawDynamicHorizonLine(roll, pitch, deg, 24, ORG, true, deg);

}


static void drawFixedOuterRing() {

    for(int r=RING_IN; r<=RING_OUT; r++) circle(CX,CY,r,MGRY);

    for(int y=CY; y<LCD_H; y++){

        for(int x=0; x<LCD_W; x++){

            int dx=x-CX, dy=y-CY, r2=dx*dx+dy*dy;

            if(r2>=RING_IN*RING_IN && r2<=RING_OUT*RING_OUT) buf()[y*LCD_W+x]=DGRY;

        }

    }

    for(int deg=10; deg<=45; deg+=10){

        float al=(90.0f+deg)*(float)M_PI/180.0f;

        float ar=(90.0f-deg)*(float)M_PI/180.0f;

        int r1=RING_IN+4, r2=RING_OUT-3;

        thickline(CX+(int)(r1*cosf(al)), CY-(int)(r1*sinf(al)), CX+(int)(r2*cosf(al)), CY-(int)(r2*sinf(al)), WHT, 2);

        thickline(CX+(int)(r1*cosf(ar)), CY-(int)(r1*sinf(ar)), CX+(int)(r2*cosf(ar)), CY-(int)(r2*sinf(ar)), WHT, 2);


        char buf2[5];

        int lx=CX+(int)((RING_IN-20)*cosf(al)); int ly=CY-(int)((RING_IN-20)*sinf(al));

        snprintf(buf2,sizeof(buf2),"%d",deg); numstr(lx-6, ly-6, buf2, WHT, 2);      

        lx=CX+(int)((RING_IN-20)*cosf(ar)); ly=CY-(int)((RING_IN-20)*sinf(ar));

        snprintf(buf2,sizeof(buf2),"%d",deg); numstr(lx-6, ly-6, buf2, WHT, 2);      

    }

    for(int deg=5; deg<=45; deg+=5){

        if(deg%10==0) continue;

        float al=(90.0f+deg)*(float)M_PI/180.0f; float ar=(90.0f-deg)*(float)M_PI/180.0f;

        int r1=RING_IN+4, r2=RING_IN+12;

        if(CY-(int)((RING_IN+8)*sinf(al)) >= CY){

            thickline(CX+(int)(r1*cosf(al)), CY-(int)(r1*sinf(al)), CX+(int)(r2*cosf(al)), CY-(int)(r2*sinf(al)), LGRY, 1);

            numstr(CX+(int)((RING_IN-16)*cosf(al))-6, CY-(int)((RING_IN-16)*sinf(al))-4, "5", LGRY, 1);

        }

        if(CY-(int)((RING_IN+8)*sinf(ar)) >= CY){

            thickline(CX+(int)(r1*cosf(ar)), CY-(int)(r1*sinf(ar)), CX+(int)(r2*cosf(ar)), CY-(int)(r2*sinf(ar)), LGRY, 1);

            numstr(CX+(int)((RING_IN-16)*cosf(ar))-9, CY-(int)((RING_IN-16)*sinf(ar))-4, "5", LGRY, 1);

        }

    }

    float a=90.0f*(float)M_PI/180.0f;

    int tx=CX+(int)((RING_IN-2)*cosf(a)), ty_=CY-(int)((RING_IN-2)*sinf(a));

    int b1x=CX+(int)((RING_OUT-3)*cosf(a+0.06f)), b1y=CY-(int)((RING_OUT-3)*sinf(a+0.06f));

    int b2x=CX+(int)((RING_OUT-3)*cosf(a-0.06f)), b2y=CY-(int)((RING_OUT-3)*sinf(a-0.06f));

    for(int ty2=min(ty_,min(b1y,b2y)); ty2<=max(ty_,max(b1y,b2y)); ty2++){

        float t1=(float)(ty2-ty_)/(b1y-ty_+1); int xa=tx+(int)((b1x-tx)*t1), xb=tx+(int)((b2x-tx)*t1);

        if(xa>xb){int t=xa;xa=xb;xb=t;} hline(xa,ty2,xb-xa+1,WHT);

    }

    for(int r=RING_OUT;r<=RING_OUT+2;r++) circle(CX,CY,r,DGRY);

    circle(CX,CY,RING_IN-1,DGRY);

}


static void drawFixedVehicleReference() {

    circle(CX, CY, 6, RED); circle(CX, CY, 5, RED);

    thickline(CX - 70, CY, CX - 20, CY, RED, 4); thickline(CX - 70, CY, CX - 70, CY + 15, RED, 4);

    thickline(CX + 20, CY, CX + 70, CY, RED, 4); thickline(CX + 70, CY, CX + 70, CY + 15, RED, 4);

}


static void drawReadout(float roll,float pitch){

    int bx=40,by=LCD_H-72,bw=400,bh=64; frect(bx,by,bw,bh,DGRY);

    for(int t=0;t<2;t++){

        hline(bx,by+t,bw,LGRY); hline(bx,by+bh-1-t,bw,LGRY);

        vline(bx+t,by,bh,LGRY); vline(bx+bw-1-t,by,bh,LGRY);}

    vline(bx+bw/2,by+4,bh-8,LGRY);

    numstr(bx+60,by+8,"ROLL",WHT,2); numstr(bx+bw/2+50,by+8,"PITCH",WHT,2);

    char rs[12],ps[12]; snprintf(rs,12,"%+4.0f",roll); snprintf(ps,12,"%+4.0f",pitch);

    numstr(CX - 85, by + 32, rs, WHT, 3); numstr(CX + 25, by + 32, ps, WHT, 3);

}


static void showZeroConfirm(){

    frect(CX-70,CY-20,140,40,0x07E0u); numstr(CX-54,CY-10,"ZEROED",BLK,2);

    fb_flush_with_45_rotation(); delay(800);}


static void renderFrame(float roll, float pitch){

    drawDynamicBackground(roll, pitch);

    drawFixedOuterRing();

   

    // ─── UPDATED: HIGH-VISIBILITY BOLD ROLL POINTER NEEDLE ───

    // Fixed: Inverted the rotation direction (-roll) so it tracks correctly.

    // Fixed: Extended the length and thickness so it looks like a prominent indicator needle.

    float rad = -roll * (float)M_PI / 180.0f;

    float cos_r = cosf(rad);

    float sin_r = sinf(rad);

   

    // Define the needle length (running from deep inside the dial out to the edge)

    int needle_start_r = 165;

    int needle_end_r   = 193;

   

    int start_x = CX - (int)(needle_start_r * sin_r);

    int start_y = CY - (int)(needle_start_r * cos_r);

    int end_x   = CX - (int)(needle_end_r * sin_r);

    int end_y   = CY - (int)(needle_end_r * cos_r);

   

    // Draw a bold 4-pixel thick center spine

    thickline(start_x, start_y, end_x, end_y, RED, 4);


    // Draw secondary flanking lines slightly offset to create a visible arrowhead/tapered look at the tip

    float side_rad = rad + 0.02f;

    thickline(CX - (int)(180 * sinf(side_rad)), CY - (int)(180 * cosf(side_rad)), end_x, end_y, RED, 2);

    side_rad = rad - 0.02f;

    thickline(CX - (int)(180 * sinf(side_rad)), CY - (int)(180 * cosf(side_rad)), end_x, end_y, RED, 2);

    // ─────────────────────────────────────────────────────────────────


    drawFixedVehicleReference();

    drawReadout(roll, pitch);

   

    // Process the 45-degree graphics matrix rotation right before pushing to screen pins

    fb_flush_with_45_rotation();

}


// ─────────────────────────────────────────────────────────────

//  SETUP

// ─────────────────────────────────────────────────────────────

void setup(){

    Serial.begin(115200); delay(500);

    Wire.begin(I2C_SDA,I2C_SCL); Wire.setClock(400000);

    TCA9554PWR_Init(); Set_EXIO(EXIO_PIN8,0);

    ledcAttach(LCD_BL,20000,10); ledcWrite(LCD_BL,900);

    ST7701_Reset(); ST7701_Init();

    fb_init();

    qmi_init();

    load_offsets();

    renderFrame(0,0);

}


// ─────────────────────────────────────────────────────────────

//  LOOP (HARDWARE MOUNT BALANCED: Corrected Plane Assignments)

// ─────────────────────────────────────────────────────────────

void loop(){

    static uint32_t imu_t=0, disp_t=0, touch_start=0;

    static bool touching=false, zeroed=false;

    uint32_t now = millis();


    // IMU processing loop at 100Hz

    if(now - imu_t >= 10){

        imu_t = now;

        float ax, ay, az, gx, gy, gz;

        if(qmi_accel(ax, ay, az) && qmi_gyro(gx, gy, gz)) {

           

            // ─── STEP 1: PHYSICAL HARDWARE AXIS MAPPING ───

            float rot_k = 0.707106f;

            float true_ax = (ax * rot_k) - (ay * rot_k);

            float true_ay = (ax * rot_k) + (ay * rot_k);

           

            // ─── STEP 2: CORRECTED TRIGONOMETRIC PLACEMENT ───

            // Maps the decoupled vectors to their true physical gauge channels

            float raw_roll  = -atan2f(true_ax, sqrtf(true_ay*true_ay + az*az)) * (180.0f / (float)M_PI);

            float raw_pitch = atan2f(true_ay, az) * (180.0f / (float)M_PI);


            // Clean wrapping bounds checks

            while (raw_roll > 180.0f)  raw_roll -= 360.0f;

            while (raw_roll < -180.0f) raw_roll += 360.0f;

            while (raw_pitch > 180.0f)  raw_pitch -= 360.0f;

            while (raw_pitch < -180.0f) raw_pitch += 360.0f;


            static float roll_buffer[FILTER_SAMPLES] = {0};

            static float pitch_buffer[FILTER_SAMPLES] = {0};

           

            cf_roll  = apply_dampening(raw_roll, roll_buffer);

            cf_pitch = apply_dampening(raw_pitch, pitch_buffer);

           

            filter_idx = (filter_idx + 1) % FILTER_SAMPLES;

            filter_warmed_up = true;

        }

    }


    // Touch hold calibration zeroing check (5 seconds)

    bool tp = touch_pressed();

    if(tp && !touching){touching = true; touch_start = now; zeroed = false;}

    if(!tp){touching = false; zeroed = false;}

    if(touching && !zeroed && (now - touch_start >= 5000)){

        save_offsets(cf_roll, cf_pitch); zeroed = true;

        filter_warmed_up = false;

        cf_roll = 0; cf_pitch = 0;

        showZeroConfirm(); renderFrame(0,0); return;

    }


    // Display update rendering loop at 10Hz

    if(now - disp_t >= 100){

        disp_t = now;

        float roll  = cf_roll - roll_off;

        float pitch = cf_pitch - pitch_off;

       

        while (roll > 180.0f)  roll -= 360.0f;

        while (roll < -180.0f) roll += 360.0f;

        while (pitch > 180.0f)  pitch -= 360.0f;

        while (pitch < -180.0f) pitch += 360.0f;


        renderFrame(roll, pitch);

        Serial.printf("Roll:%+6.0f  Pitch:%+6.0f\n", roll, pitch);

    }

} 