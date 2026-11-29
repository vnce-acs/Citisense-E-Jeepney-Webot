#ifndef NFC_CONFIG_H
#define NFC_CONFIG_H

#include <Arduino.h>

const int NFC_STATION = 4;

// ======================= THE LIST OF NFC STICKERS =======================
struct Nfc {
  int purpose;          // what the sticker is for (one of the purposes above)
  const char* name;     // the name of the sticker (shown on the OLED for stations)
  byte len;             // how many bytes the UID has (0 = not set yet)
  byte uid[7];          // the UID bytes (a UID has at most 7 bytes here)
};

Nfc nfcList[] = {
  { NFC_STATION,        "Thirstop",  7, {0x04,0x9B,0x68,0x48,0x9E,0x61,0x80} },      // bus station 1 (the bus goes here first)
  { NFC_STATION,        "E.S.P Corp",  7, {0x04,0x20,0x8D,0x49,0x9E,0x61,0x80} },      // bus station 2
  { NFC_STATION,        "Parksilica",  7, {0x04,0x9E,0x00,0x44,0x9E,0x61,0x80} },      // bus station 3
  { NFC_STATION,        "Lilim",  7, {0x04,0x10,0x6C,0x49,0x9E,0x61,0x80} },      // bus station 4
};

// The number of rows in the list above.
const int NFC_COUNT = sizeof(nfcList) / sizeof(nfcList[0]);

#endif
