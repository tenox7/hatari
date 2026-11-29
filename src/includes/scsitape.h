/*
  Hatari - scsitape.h

  This file is distributed under the GNU General Public License, version 2
  or at your option any later version. Read the file gpl.txt for details.
*/

#ifndef HATARI_SCSITAPE_H
#define HATARI_SCSITAPE_H

#include <stdio.h>
#include <stdint.h>
#include "hdc.h"

extern bool ScsiTape_Init(SCSI_DEV *dev, int id, const char *spec);
extern void ScsiTape_UnInit(void);
extern void ScsiTape_EmulateCommand(SCSI_CTRLR *ctr);
extern int ScsiTape_DataOutLen(int id, const uint8_t *cdb, int *direction);
extern void ScsiTape_DataOut(SCSI_CTRLR *ctr);

#endif /* HATARI_SCSITAPE_H */
