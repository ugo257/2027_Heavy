#include "heavy_arm_link.h"
#include <string.h>

static uint16_t crc16(const uint8_t *data, unsigned count)
{
    uint16_t crc = 0xffffu;
    for (unsigned i = 0; i < count; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u));
    }
    return crc;
}

void heavy_arm_link_encode(const HeavyArmLinkFrame *frame,
                           uint8_t bytes[HEAVY_LINK_FRAME_SIZE])
{
    bytes[0] = 0xa5;
    bytes[1] = 0x5a;
    bytes[2] = 1;
    bytes[3] = frame->type;
    bytes[4] = frame->flags;
    for (unsigned i = 0; i < 4; ++i)
        bytes[5+i] = (uint8_t)(frame->token >> (8*i));
    const uint16_t crc = crc16(bytes + 2, 7);
    bytes[9] = (uint8_t)crc;
    bytes[10] = (uint8_t)(crc >> 8);
}

bool heavy_arm_link_stop_ack(const HeavyArmLinkFrame *frame, uint32_t token,
                             uint32_t age_ms)
{
    return frame->type == HEAVY_LINK_REPLY && frame->token == token &&
        age_ms <= HEAVY_LINK_TIMEOUT_MS && (frame->flags & HEAVY_LINK_STOPPED) &&
        !(frame->flags & HEAVY_LINK_DISABLED);
}

bool heavy_arm_link_byte(HeavyArmLinkParser *p, uint8_t byte, HeavyArmLinkFrame *out)
{
    if (!p->used && byte != 0xa5) return false;
    if (p->used == 1 && byte != 0x5a) {
        p->used = byte == 0xa5 ? 1u : 0u;
        return false;
    }
    p->bytes[p->used++] = byte;
    if (p->used < HEAVY_LINK_FRAME_SIZE) return false;
    const uint8_t *b = p->bytes;
    const bool valid = b[2] == 1 && (b[3] == HEAVY_LINK_REQUEST || b[3] == HEAVY_LINK_REPLY) &&
        !(b[4] & ~3u) && crc16(b + 2, 7) == ((uint16_t)b[9] | (uint16_t)b[10] << 8);
    p->used = 0;
    if (!valid) {
        for (unsigned i = 1; i < HEAVY_LINK_FRAME_SIZE; ++i) {
            if (b[i] == 0xa5 && (i+1 == HEAVY_LINK_FRAME_SIZE || b[i+1] == 0x5a)) {
                p->used = HEAVY_LINK_FRAME_SIZE - i;
                memmove(p->bytes, p->bytes + i, p->used);
                break;
            }
        }
        return false;
    }
    *out = (HeavyArmLinkFrame){b[3], b[4], (uint32_t)b[5] | (uint32_t)b[6] << 8 |
                              (uint32_t)b[7] << 16 | (uint32_t)b[8] << 24};
    return true;
}

void heavy_arm_peer_receive(HeavyArmPeer *peer, const HeavyArmLinkFrame *frame,
                            uint32_t now_ms)
{
    if (frame->type != HEAVY_LINK_REQUEST) return;
    *peer = (HeavyArmPeer){*frame, now_ms, true};
}

uint8_t heavy_arm_peer_command(const HeavyArmPeer *peer, uint32_t now_ms)
{
    if (!peer->valid || now_ms - peer->received_ms > HEAVY_LINK_TIMEOUT_MS)
        return HEAVY_LINK_STOP | HEAVY_LINK_DISABLE;
    return peer->request.flags;
}

bool heavy_arm_peer_reply(const HeavyArmPeer *peer, uint32_t now_ms,
                          bool stopped, bool disabled, HeavyArmLinkFrame *out)
{
    if (!peer->valid || now_ms - peer->received_ms > HEAVY_LINK_TIMEOUT_MS) return false;
    *out = (HeavyArmLinkFrame){HEAVY_LINK_REPLY,
        (stopped ? HEAVY_LINK_STOPPED : 0) | (disabled ? HEAVY_LINK_DISABLED : 0),
        peer->request.token};
    return true;
}
