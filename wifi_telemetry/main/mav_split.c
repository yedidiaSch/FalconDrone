#include "mav_split.h"

#define STX_V1 0xFEu
#define STX_V2 0xFDu
#define V2_FLAG_SIGNED 0x01u

void mav_split_init(MavSplit *s)
{
    s->pos = 0;
    s->need = 0;
    s->done = false;
    s->skipped = 0;
}

bool mav_split_byte(MavSplit *s, uint8_t b)
{
    if (s->done) {                           /* previous frame was handed out */
        s->pos = 0;
        s->need = 0;
        s->done = false;
    }

    if (s->pos == 0) {                       /* hunting for a start byte */
        if (b != STX_V1 && b != STX_V2) {
            s->skipped++;
            return false;
        }
        s->buf[s->pos++] = b;
        return false;
    }

    s->buf[s->pos++] = b;

    if (s->need == 0) {
        if (s->buf[0] == STX_V1 && s->pos == 2) {
            s->need = (uint16_t)(8u + s->buf[1]);
        } else if (s->buf[0] == STX_V2 && s->pos == 3) {
            s->need = (uint16_t)(12u + s->buf[1] + ((s->buf[2] & V2_FLAG_SIGNED) ? 13u : 0u));
        }
    }

    /* need <= 12 + 255 + 13 = 280 = MAV_SPLIT_MAX_FRAME, so buf never overflows. */
    if (s->need != 0 && s->pos == s->need) {
        s->done = true;
        return true;
    }
    return false;
}
