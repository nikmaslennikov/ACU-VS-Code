#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tuner.h"
#pragma pack(push, 1)
typedef struct SignalStatus {
  uint8_t locked;
  union {
    struct {
      int16_t cnrx80 : 10;
      int16_t demodLocked : 1;
    };
    uint16_t packedCNR;
  };
  int8_t strengthx10;
  uint32_t frequencyKHz;
  uint32_t symbolRate;
} SignalStatus;

typedef union SignalReport {
  struct {
    int16_t cnrx10 : 10;
    int16_t reserved : 5;
    int16_t demodLocked : 1;
  };
  uint16_t packedSignalReport;
} SignalReport;
#pragma pack(pop)

typedef struct Buffer {
  const uint8_t *data;
  unsigned int len;
  unsigned int head;
  uint8_t crc;
} Buffer;


void bufferFrom(Buffer *buffer, const uint8_t *data, unsigned int len) {
  buffer->data = data;
  buffer->len = len;
  buffer->head = 0;
  buffer->crc = 0;
}

uint8_t readU8(Buffer *buffer) {
  unsigned int head = buffer->head;
  if (head < buffer->len) {
    uint8_t datum = buffer->data[head];
    ++buffer->head;
    buffer->crc ^= datum;
    return datum;
  }
  return 0x00;
}

uint16_t readU16(Buffer *buffer) {
  return readU8(buffer) << 8 | readU8(buffer);
}

uint32_t readU32(Buffer *buffer) {
  return readU16(buffer) << 16 | readU16(buffer);
}

void parseSignalStatus(const uint8_t *data, unsigned int len) {
  SignalStatus signalStatus;
  Buffer buffer;
  bufferFrom(&buffer, data, len);
  if (readU8(&buffer) == 0xAF && readU8(&buffer) == 0xA3) {
    unsigned int length = readU8(&buffer);
    if (length == sizeof(signalStatus) + 1) {
      signalStatus.locked = readU8(&buffer);
      signalStatus.packedCNR = readU16(&buffer);
      signalStatus.strengthx10 = readU8(&buffer);
      signalStatus.frequencyKHz = readU32(&buffer);
      signalStatus.symbolRate = readU32(&buffer);
      readU8(&buffer);
      if (buffer.crc == 0) {
        printf("locked: %u demodLocked: %u CNR: %.1f dB strength: %.1f dBm frequency: %u KHz symbol rate: %u bps\n",
            signalStatus.locked, !!signalStatus.demodLocked,
            0.125 * signalStatus.cnrx80, 0.1 * signalStatus.strengthx10,
            signalStatus.frequencyKHz, signalStatus.symbolRate);
      } else
        printf("Something is not good on A3 message\n");
    } else
      printf("Signal: %u，Length: %u\n", sizeof(signalStatus) + 1, length);
  } else
    printf("Not A3 msgn");
}

void parseSignalReport(const uint8_t *data, unsigned int len) {
  SignalReport signalReport;
  Buffer buffer;
  bufferFrom(&buffer, data, len);
  if (readU8(&buffer) == 0xAF && readU8(&buffer) == 0xB1) {
    unsigned int length = readU8(&buffer);
    if (length == sizeof(signalReport) + 1) {
      signalReport.packedSignalReport = readU16(&buffer);
      readU8(&buffer);
      if (buffer.crc == 0) {
        printf("demod lock: %u CNR: %.1f dB\n",
            !!signalReport.demodLocked, 0.1 * signalReport.cnrx10);
      } else
        printf("Bad CRC \n");
    } else
      printf("Signal: %u，Length: %u\n", sizeof(signalReport) + 1, length);
  } else
    printf("Error\n");
}

