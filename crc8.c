/*
 * crc8.c
 *
 *  Created on: May 13, 2025
 *      Author: farm008u001
 */
#include "crc8.h"

uint8_t crc8tab[crclen];


void init_crc8()
{
    uint8_t crc;

    for (uint16_t i = 0; i < 256; i++)
    {
        crc = i;
        for (uint8_t j = 0; j < 8; j++)
        {
        	crc = (crc << 1) ^ ((crc & 0x80) ? 0xD5 : 0);
        }
        crc8tab[i] = crc & 0xFF;
    }
}

uint8_t calc(const uint8_t *data, uint16_t len)
{
	uint8_t crc = 0;
    while (len--)
    {
        crc = crc8tab[crc ^ *data++];
    }
    return crc;
}
