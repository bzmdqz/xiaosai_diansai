//
// Created by BZMDQZ on 2026/2/16.
//

#ifndef XUNJIXIAOCHE_MENU_H
#define XUNJIXIAOCHE_MENU_H

#include <stdint.h>

typedef struct {
    uint8_t page_now;
    uint8_t back;
    uint8_t next;
    void (*current_operation)(void);
} Page;

extern uint8_t func_index;

void page1(void);
void page2(void);
void page3(void);
void menu_operation(void);

#endif //XUNJIXIAOCHE_MENU_H