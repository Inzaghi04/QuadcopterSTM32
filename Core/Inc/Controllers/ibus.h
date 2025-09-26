#ifndef __IBUS_H
#define __IBUS_H
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
extern uint8_t ibus_buf[32];
extern uint8_t framebuf[32];
extern volatile bool ibus_frame_ready;
extern uint16_t roll, pitch, yaw, throttle, AUX1;
extern uint16_t channels[14];
bool check_ibus(uint8_t* buf);
void parse_ibus(uint8_t* buf);
#endif