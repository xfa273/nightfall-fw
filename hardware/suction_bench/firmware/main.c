// NB01  /  Seeed XIAO RP2040, USB CDC, read-only pressure stream
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"

enum { FLOOR_ADDR=0x5c, REF_ADDR=0x5d, SDA=6, SCL=7 };
static bool get(uint8_t addr, uint8_t reg, uint8_t *dst, size_t count) {
    if (count>1) reg |= 0x80;
    return i2c_write_timeout_us(i2c1,addr,&reg,1,true,4000)==1 &&
           i2c_read_timeout_us(i2c1,addr,dst,count,false,4000)==(int)count;
}

static bool put_reg(uint8_t addr,uint8_t reg,uint8_t value) {
    uint8_t pair[]={reg,value};
    return i2c_write_timeout_us(i2c1,addr,pair,2,false,4000)==2;
}

static bool start(uint8_t a) {
    uint8_t v;
    if (!get(a,0x0f,&v,1) || v!=0xbd) return false;
    // Power down, 512 pressure / 64 temperature averages, no FIFO,
    // continuous 25 Hz, BDU. Read back the active configuration.
    return put_reg(a,0x20,0) && put_reg(a,0x10,0x0f) &&
           put_reg(a,0x21,0) && put_reg(a,0x20,0xc4) &&
           get(a,0x20,&v,1) && v==0xc4;
}

// 1 new sample, 0 no sample, -1 I/O error or out of span
static int poll_sensor(uint8_t a, int *p, int *t) {
    uint8_t s, b[5];
    if (!get(a,0x27,&s,1)) return -1;
    if (!(s&2)) return 0;
    if (!get(a,0x28,b,5)) return -1;
    *p=b[0] | (b[1]<<8) | (b[2]<<16);
    *t=(int16_t)(b[3] | (b[4]<<8));
    return (*p>=260*4096 && *p<=1260*4096) ? 1 : -1;
}

static unsigned ms_now(void) { return to_ms_since_boot(get_absolute_time()); }

int main(void) {
    stdio_init_all();
    gpio_init(25);
    gpio_set_dir(25,GPIO_OUT);
    gpio_put(25,1);
    i2c_init(i2c1,100000);
    gpio_set_function(SDA,GPIO_FUNC_I2C);
    gpio_set_function(SCL,GPIO_FUNC_I2C);
    sleep_ms(200);
    unsigned seq=0;
    for (;;) {
        if (!start(FLOOR_ADDR)) {
            printf("NB01,ERR,U1\n");
            sleep_ms(500);
            continue;
        }
        bool dual=start(REF_ADDR);
        unsigned last=ms_now(), ref_ms=last;
        int p=0,t=0,ref=0,rt=0;
        for (;;) {
            int b=dual ? poll_sensor(REF_ADDR,&ref,&rt) : 0;
            if (b==1) ref_ms=ms_now();
            int a=poll_sensor(FLOOR_ADDR,&p,&t);
            unsigned now=ms_now();
            if (a<0 || b<0 || now-last>350 || (dual && now-ref_ms>150)) {
                printf("NB01,ERR,%s\n",a<0 || now-last>350 ? "U1":"U2");
                gpio_put(25,1);
                sleep_ms(300);
                break;
            }
            if (a>0) {
                last=now;
                if (!dual || ref) {
                    // Raw ST counts. Phase of U2 is independent; preserve reference age.
                    printf("NB01,%u,%u,%d,%d,%d,%d,%u\n",seq,now,p,t,ref,rt,dual?now-ref_ms:0);
                    gpio_put(25, (seq++/12)&1);
                }
            }
            sleep_ms(2);
        }
    }
}
