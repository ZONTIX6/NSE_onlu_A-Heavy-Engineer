#include "st7796s.h"
#include "stm32f4xx_hal.h"
#include <string.h>

enum {
    LCD_WIDTH=480, LCD_HEIGHT=320, ROWS=4, ROW_HEIGHT=LCD_HEIGHT/ROWS,
    TEXT_MAX=8, GLYPH_WIDTH=5, GLYPH_HEIGHT=7, SCALE_X=9, SCALE_Y=11,
    ADVANCE=56
};

static SPI_HandleTypeDef spi;
static uint8_t scanline[2*LCD_WIDTH];
static bool initialized;

static void output(GPIO_TypeDef *port,uint32_t pins) {
    GPIO_InitTypeDef gpio={.Pin=pins,.Mode=GPIO_MODE_OUTPUT_PP,.Speed=GPIO_SPEED_FREQ_HIGH};
    HAL_GPIO_Init(port,&gpio);
}

static bool transmit(const uint8_t *data,uint16_t size) {
    return HAL_SPI_Transmit(&spi,(uint8_t *)data,size,4u)==HAL_OK;
}

/* CS stays asserted from the command through its optional payload. */
static bool command(uint8_t op,const uint8_t *args,uint8_t size) {
    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_4,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_2,GPIO_PIN_RESET);
    bool ok=transmit(&op,1);
    if(ok && size) {
        HAL_GPIO_WritePin(GPIOC,GPIO_PIN_2,GPIO_PIN_SET);
        ok=transmit(args,size);
    }
    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_4,GPIO_PIN_SET);
    return ok;
}

bool St7796s_Init(void) {
    initialized=false;
    /* J34: J2=CS, M1=RESET, L1=DC, K1=MOSI, K2=SCK, N1=backlight. */
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_SPI4_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_4,GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4,GPIO_PIN_RESET);
    output(GPIOE,GPIO_PIN_4);
    output(GPIOC,GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4);
    GPIO_InitTypeDef bus={.Pin=GPIO_PIN_6|GPIO_PIN_12,.Mode=GPIO_MODE_AF_PP,
        .Speed=GPIO_SPEED_FREQ_HIGH,.Alternate=GPIO_AF5_SPI4};
    HAL_GPIO_Init(GPIOE,&bus);
    spi.Instance=SPI4;
    spi.Init=(SPI_InitTypeDef){.Mode=SPI_MODE_MASTER,.Direction=SPI_DIRECTION_1LINE,
        .DataSize=SPI_DATASIZE_8BIT,.CLKPolarity=SPI_POLARITY_LOW,.CLKPhase=SPI_PHASE_1EDGE,
        .NSS=SPI_NSS_SOFT,.BaudRatePrescaler=SPI_BAUDRATEPRESCALER_4,
        .FirstBit=SPI_FIRSTBIT_MSB,.CRCCalculation=SPI_CRCCALCULATION_DISABLE};
    if(HAL_SPI_Init(&spi)!=HAL_OK) return false;

    HAL_Delay(100);
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_3,GPIO_PIN_SET);
    HAL_Delay(50);
    /* MSP4020/4021 panel power, porch and gamma values from the module example.
     * MADCTL selects landscape BGR. COLMOD selects RGB565. */
    static const struct { uint8_t op,size,args[14]; } init[]={
        {0xF0,1,{0xC3}}, {0xF0,1,{0x96}}, {0x36,1,{0x28}}, {0x3A,1,{0x55}},
        {0xB0,1,{0x80}}, {0xB6,2,{0x00,0x02}}, {0xB5,4,{0x02,0x03,0x00,0x04}},
        {0xB1,2,{0x80,0x10}}, {0xB4,1,{0x00}}, {0xB7,1,{0xC6}}, {0xC5,1,{0x24}},
        {0xE4,1,{0x31}}, {0xE8,8,{0x40,0x8A,0x00,0x00,0x29,0x19,0xA5,0x33}},
        {0xC2,1,{0xA7}},
        {0xE0,14,{0xF0,0x09,0x13,0x12,0x12,0x2B,0x3C,0x44,0x4B,0x1B,0x18,0x17,0x1D,0x21}},
        {0xE1,14,{0xF0,0x09,0x13,0x0C,0x0D,0x27,0x3B,0x44,0x4D,0x0B,0x17,0x17,0x1D,0x21}},
        {0xF0,1,{0xC3}}, {0xF0,1,{0x69}}, {0x13,0,{0}}, {0x11,0,{0}}
    };
    for(unsigned n=0;n<sizeof init/sizeof init[0];n++) {
        if(!command(init[n].op,init[n].args,init[n].size)) return false;
    }
    HAL_Delay(120);
    initialized=command(0x29,NULL,0);
    return initialized;
}

static uint8_t glyph(char c,unsigned row) {
    static const uint8_t digits[10][GLYPH_HEIGHT]={
        {14,17,19,21,25,17,14}, {4,12,4,4,4,4,14}, {14,17,1,2,4,8,31},
        {30,1,1,14,1,1,30}, {2,6,10,18,31,2,2}, {31,16,16,30,1,1,30},
        {14,16,16,30,17,17,14}, {31,1,2,4,8,8,8}, {14,17,17,14,17,17,14},
        {14,17,17,15,1,1,14}
    };
    static const struct { char c; uint8_t rows[GLYPH_HEIGHT]; } other[]={
        {'P',{30,17,17,30,16,16,16}}, {'I',{31,4,4,4,4,4,31}},
        {'C',{14,17,16,16,16,17,14}}, {'K',{17,18,20,24,20,18,17}},
        {'L',{16,16,16,16,16,16,31}}, {'A',{14,17,17,31,17,17,17}},
        {'E',{31,16,16,30,16,16,31}}, {'+',{0,4,4,31,4,4,0}},
        {'-',{0,0,0,31,0,0,0}}
    };
    if(c>='0' && c<='9') return digits[c-'0'][row];
    for(unsigned n=0;n<sizeof other/sizeof other[0];n++) {
        if(c==other[n].c) return other[n].rows[row];
    }
    return 0;
}

static void format_rows(const St7796sMatch *snapshot,char rows[ROWS][TEXT_MAX+1]) {
    memcpy(rows[0],"---+---+",9);
    memcpy(rows[1],"---+---",8);
    memcpy(rows[2],"PICK  00",9);
    memcpy(rows[3],"PLACE 00",9);
    if(snapshot->task_valid) {
        for(unsigned batch=0;batch<2;batch++) {
            for(unsigned n=0;n<6;n++) {
                uint8_t digit=snapshot->digits[6*batch+n];
                if(digit>=1 && digit<=6) rows[batch][n+(n>=3)]=(char)('0'+digit);
            }
        }
    }
    const uint16_t counts[]={snapshot->correct_pick_count,snapshot->correct_place_count};
    for(unsigned n=0;n<2;n++) {
        rows[2+n][6]=counts[n]<=99 ? (char)('0'+counts[n]/10) : '-';
        rows[2+n][7]=counts[n]<=99 ? (char)('0'+counts[n]%10) : '-';
    }
}

static void raster_line(const char *text,unsigned glyph_row,uint16_t color) {
    memset(scanline,0,sizeof scanline);
    unsigned length=(unsigned)strlen(text);
    unsigned x=(LCD_WIDTH-((length-1)*ADVANCE+GLYPH_WIDTH*SCALE_X))/2;
    for(unsigned n=0;n<length;n++,x+=ADVANCE) {
        uint8_t bits=glyph(text[n],glyph_row);
        for(unsigned column=0;column<GLYPH_WIDTH;column++) {
            if(!(bits&(1u<<(GLYPH_WIDTH-1-column)))) continue;
            unsigned offset=2*(x+column*SCALE_X);
            for(unsigned pixel=0;pixel<SCALE_X;pixel++,offset+=2) {
                scanline[offset]=(uint8_t)(color>>8);
                scanline[offset+1]=(uint8_t)color;
            }
        }
    }
}

static bool draw_row(unsigned row,const char *text) {
    unsigned top=row*ROW_HEIGHT,bottom=top+ROW_HEIGHT-1;
    const uint8_t x[]={0,0,(LCD_WIDTH-1)>>8,(LCD_WIDTH-1)&255};
    const uint8_t y[]={(uint8_t)(top>>8),(uint8_t)top,(uint8_t)(bottom>>8),(uint8_t)bottom};
    if(!command(0x2A,x,sizeof x) || !command(0x2B,y,sizeof y)) return false;

    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_4,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_2,GPIO_PIN_RESET);
    const uint8_t write_ram=0x2C;
    bool ok=transmit(&write_ram,1);
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_2,GPIO_PIN_SET);
    for(unsigned line=0;ok && line<ROW_HEIGHT;line++) {
        if(line<1 || line>=1+GLYPH_HEIGHT*SCALE_Y) memset(scanline,0,sizeof scanline);
        else if((line-1)%SCALE_Y==0) raster_line(text,(line-1)/SCALE_Y,row<2?0xFFFF:0x07FF);
        ok=transmit(scanline,sizeof scanline);
    }
    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_4,GPIO_PIN_SET);
    return ok;
}

bool St7796s_Show(const St7796sMatch *match) {
    if(!initialized || !match) return false;
    char rows[ROWS][TEXT_MAX+1]={{0}};
    format_rows(match,rows);
    for(unsigned row=0;row<ROWS;row++) {
        if(!draw_row(row,rows[row])) {
            HAL_GPIO_WritePin(GPIOC,GPIO_PIN_4,GPIO_PIN_RESET);
            initialized=false;
            return false;
        }
    }
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_4,GPIO_PIN_SET);
    return true;
}
