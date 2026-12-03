#ifndef MAV_SPLIT_H
#define MAV_SPLIT_H

/*
 * Cuts a UART byte stream into whole MAVLink frames, so each UDP datagram
 * carries complete frames (a ground station drops a frame split across two
 * datagrams if one of them is lost).
 *
 * It only reads the length fields: v1 (0xFE) = 8 + len bytes, v2 (0xFD) =
 * 12 + len (+ 13 when the "signed" incompat flag is set). The CRC is left to
 * the ground station, which checks it anyway. Bytes outside a frame are
 * skipped and counted.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MAV_SPLIT_MAX_FRAME 280u   /* MAVLINK_MAX_PACKET_LEN */

typedef struct {
    uint8_t  buf[MAV_SPLIT_MAX_FRAME];
    uint16_t pos;
    uint16_t need;      /* total frame length once known, else 0 */
    bool     done;      /* buf holds a complete frame (until the next byte) */
    uint32_t skipped;   /* bytes outside any frame */
} MavSplit;

void mav_split_init(MavSplit *s);

/* Feed one byte. Returns true when s->buf holds a complete frame of
 * s->pos bytes; the next call starts a new frame. */
bool mav_split_byte(MavSplit *s, uint8_t b);

#endif /* MAV_SPLIT_H */
