/*
  Hatari - serialnet.h

  This file is distributed under the GNU General Public License, version 2
  or at your option any later version. Read the file gpl.txt for details.

  A network on the serial port (Modem 1): SLIP and PPP for the guest.
*/

#ifndef HATARI_SERIALNET_H
#define HATARI_SERIALNET_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* The network runs: the serial port goes to it. */
extern bool SerialNet_IsOn(void);

/* Start, stop or change the network as the configuration says. */
extern void SerialNet_Apply(void);
extern void SerialNet_UnInit(void);

/* The guest starts again: forget its SLIP or PPP. */
extern void SerialNet_Reset(void);

/* A byte from the guest. */
extern void SerialNet_PutByte(uint8_t b);

/* The next byte for the guest, -1 if there is none. */
extern int SerialNet_GetByte(void);

extern void SerialNet_Vbl(void);

/* One line for people: "" when it is off. */
extern void SerialNet_Info(char *buf, size_t len);

#endif
