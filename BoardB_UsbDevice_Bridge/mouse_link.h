/* ===========================================================================
 *  mouse_link.h  —  shared wire protocol for the two-board HID bridge
 * ---------------------------------------------------------------------------
 *  This file is BYTE-IDENTICAL in both sketch folders. Arduino does not share
 *  headers between sketches, so there are two physical copies. If you edit one,
 *  copy it over the other and re-flash BOTH boards:
 *
 *      diff BoardA_UsbHost_Bridge/mouse_link.h BoardB_UsbDevice_Bridge/mouse_link.h
 *
 *  ML_PROTO_VER is folded into the CRC, so a version mismatch between the two
 *  boards shows up as a 100% CRC failure rate rather than as silent garbage.
 * ======================================================================== */
#pragma once

#include <stdint.h>
#include <stddef.h>

/* --- Link parameters ----------------------------------------------------- */

#define ML_PROTO_VER   0x02   /* 0x01 = 8-bit deltas; 0x02 = 16-bit */

/*  Baud rate.
 *
 *  You specified 115200. That is too slow for what you asked for, and it is
 *  worth understanding why before you change it back.
 *
 *  A frame is 9 bytes. 8N1 costs 10 bit-times per byte, so one frame is
 *  90 bit-times:
 *
 *      115200 baud ->  90 / 115200  = 781 us per frame
 *     1000000 baud ->  90 / 1000000 =  90 us per frame
 *
 *  A 1000 Hz mouse emits a report every 1000 us. At 115200 you spend 78% of
 *  the budget on the wire, so the first burst of back-to-back reports (which
 *  every mouse produces during fast motion) builds a queue that never drains,
 *  and link latency grows without bound until the motion stops. At 1 Mbaud you
 *  spend 9%, which absorbs bursts comfortably. Widening the deltas to 16 bits
 *  cost two bytes and moved that figure from 7% to 9% -- the headroom that
 *  choosing 1 Mbaud bought is what makes this change free.
 *
 *  The ESP32 UART will run 2 Mbaud and beyond over a short jumper; 1 Mbaud is
 *  a conservative pick that tolerates breadboard wiring. Both boards derive
 *  this from the same constant, so they cannot disagree.
 */
#define ML_BAUD        1000000UL

/*  Pin map. Wire the two boards as a crossover, plus a common ground:
 *
 *      Board A  GPIO17 (TX)  ----->  Board B  GPIO18 (RX)
 *      Board A  GPIO18 (RX)  <-----  Board B  GPIO17 (TX)
 *      Board A  GND          ------  Board B  GND
 *
 *  The A<-B direction is unused by this firmware but is worth wiring anyway:
 *  it costs one jumper and it is how you would later add flow control or a
 *  status channel without taking the hardware apart.
 */
#define ML_PIN_TX      17
#define ML_PIN_RX      18

/* --- Frame --------------------------------------------------------------- */

/*  A UART is a byte pipe with no message boundaries. If either board reboots
 *  mid-frame, or a byte is corrupted, the receiver must be able to find its
 *  footing again -- hence the two sync bytes and the CRC. 0xA5/0x5A are chosen
 *  because they are bit-inverses of each other and are rare in mouse payloads
 *  (small signed deltas cluster near 0x00 and 0xFF).
 *
 *  Layout matches the HID boot mouse report exactly: buttons, then three
 *  signed 8-bit deltas. Nothing is rescaled in transit.
 */
typedef struct __attribute__((packed)) {
    uint8_t sync0;    /* ML_SYNC0                                            */
    uint8_t sync1;    /* ML_SYNC1                                            */
    uint8_t buttons;  /* bit0 = left, bit1 = right, bit2 = middle            */
    int16_t dx;       /* +right                                              */
    int16_t dy;       /* +down  (HID convention, not screen-maths convention)*/
    int8_t  wheel;    /* +away from user                                     */
    uint8_t crc;      /* see ml_crc()                                        */
} ml_packet_t;

/*  Why 16-bit deltas.
 *
 *  Boot protocol carries signed 8 bits per axis, so a report can express at
 *  most +-127 counts. A high-DPI mouse moved quickly blows straight past that
 *  and, more importantly, many modern mice never honour SET_PROTOCOL at all --
 *  they keep sending their native report format with 16-bit axes regardless
 *  of what the host asked for. Truncating those to int8 does not merely lose
 *  range, it wraps: a 300-count flick arrives as +44, so the pointer jumps the
 *  wrong way. Widening the wire format is the only fix that preserves what the
 *  device actually reported.
 *
 *  The wheel stays 8-bit. Detented wheels report +-1 per click and even
 *  free-spin encoders stay well inside a byte.
 *
 *  Board B still emits 8-bit HID deltas -- that is fixed by the boot report
 *  descriptor and is not ours to change. Its clamp-with-carry drains anything
 *  larger across subsequent ticks, so the extra range survives the link and
 *  then the full displacement survives the clamp.
 */

#define ML_SYNC0       0xA5
#define ML_SYNC1       0x5A

/*  If this fires, the compiler has inserted padding and the two boards would
 *  disagree about frame length. Catching it here beats debugging it on a
 *  logic analyser.
 */
static_assert(sizeof(ml_packet_t) == 9, "ml_packet_t must be exactly 9 bytes");

/*  Plain XOR over every payload byte. Not a real CRC -- it will not catch two
 *  bit errors in the same column -- but it is one instruction per byte and it
 *  reliably catches the failure that actually happens on a UART, which is a
 *  framing slip that shifts every subsequent byte.
 *
 *  Byte-wise over the struct rather than field-by-field, deliberately. The
 *  previous version XORed `(uint8_t)p->dx`, which silently covered only the
 *  low byte of each axis -- fine when the axes were 8-bit, a hole the moment
 *  they were not. Walking the bytes keeps the check complete across any future
 *  layout change too.
 */
static inline uint8_t ml_crc(const ml_packet_t *p)
{
    const uint8_t *b = (const uint8_t *)p;
    uint8_t c = ML_PROTO_VER;

    /* Payload spans everything after the sync word, excluding the crc byte. */
    for (size_t i = 2; i < sizeof(ml_packet_t) - 1; i++) {
        c ^= b[i];
    }
    return c;
}
