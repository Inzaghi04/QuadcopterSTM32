#include "ibus.h"
uint8_t ibus_buf[32] = {0};
uint8_t framebuf[32] = {0};
volatile bool ibus_frame_ready = false;

uint16_t roll, pitch, yaw, throttle, AUX1;
uint16_t channels[14];
bool check_ibus(uint8_t* buf)
{
	if (buf[0] != 0x20 || buf[1] != 0x40)
	{	
		return false;
	}
	uint16_t sum = 0;
	for (int i = 0; i < 30; i++)
	{
		sum += buf[i];
	}
	uint16_t checksum = buf[30] | (buf[31] << 8);
	return (checksum == (uint16_t)(0xFFFF - sum));
}
void parse_ibus(uint8_t* buf)
{
	for (int i = 0; i < 14; i++)
	{
		channels[i] = buf[i * 2 + 2] | (buf[i * 2 + 3] << 8);
	}
	roll = channels[0];
	pitch = channels[1];
	throttle = channels[2];
	yaw = channels[3];
	AUX1 = channels[4];
}