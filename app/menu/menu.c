//
// Created by BZMDQZ on 2026/2/16.
//

#include "menu.h"
#include <stdio.h>
#include "key.h"
#include "OLED/oled.h"
#include "encode/encode.h"
#include "car_def.h"

uint8_t func_index = 0;
static char show[24] = {0};

static const Page table[3] = {
    {0,2,1,(page1)},
    {1,0,2,(page2)},
    {2,1,0,(page3)},
};

void menu_operation(void)
{

    if(KeyNum==1) //左翻页
    {
        func_index = table[func_index].back;
        OLED_NewFrame();
        KeyNum = 0;
    }
    if(KeyNum==2) //右翻页
    {
        func_index = table[func_index].next;
        OLED_NewFrame();
        KeyNum = 0;
    }

    table[func_index].current_operation();
}


void page1(void)
{
    int loc_mm = (int)(Location * 1000.0f);
    int tgt = (int)speed_target;

    snprintf(show, sizeof(show), "loc:%dmm", loc_mm);
    OLED_PrintString(0,0,show,&font16x16,OLED_COLOR_NORMAL);

    snprintf(show, sizeof(show), "spd_t:%d", tgt);
    OLED_PrintString(0,34,show,&font16x16,OLED_COLOR_NORMAL);

    OLED_ShowFrame();
}

void page2(void)
{
    int fb = (int)speed_feedback;
    int out = (int)speed_output;
    int ptgt = (int)place_target;
    int atgt = (int)angle_target;

    snprintf(show, sizeof(show), "spd_f:%d", fb);
    OLED_PrintString(0,1,show,&font16x16,OLED_COLOR_NORMAL);

    snprintf(show, sizeof(show), "spd_o:%d", out);
    OLED_PrintString(0,17,show,&font16x16,OLED_COLOR_NORMAL);

    snprintf(show, sizeof(show), "plc_t:%d", ptgt);
    OLED_PrintString(0,34,show,&font16x16,OLED_COLOR_NORMAL);

    snprintf(show, sizeof(show), "ang_t:%d", atgt);
    OLED_PrintString(0,51,show,&font16x16,OLED_COLOR_NORMAL);

    OLED_ShowFrame();
}

void page3(void)
{
    int pfb = (int)place_feedback;
    int afb = (int)angle_feedback;
    int po = (int)place_output;
    int ao = (int)angle_output;

    snprintf(show, sizeof(show), "plc_f:%d", pfb);
    OLED_PrintString(0,1,show,&font16x16,OLED_COLOR_NORMAL);

    snprintf(show, sizeof(show), "ang_f:%d", afb);
    OLED_PrintString(0,17,show,&font16x16,OLED_COLOR_NORMAL);

    snprintf(show, sizeof(show), "plc_o:%d", po);
    OLED_PrintString(0,34,show,&font16x16,OLED_COLOR_NORMAL);

    snprintf(show, sizeof(show), "ang_o:%d", ao);
    OLED_PrintString(0,51,show,&font16x16,OLED_COLOR_NORMAL);

    OLED_ShowFrame();
}