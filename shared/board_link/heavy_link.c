#include "heavy_link.h"

#include <string.h>

uint16_t heavy_link_crc(const uint8_t *bytes, unsigned size)
{
    uint16_t crc = 0xffffu;
    while (size--) {
        crc ^= (uint16_t)*bytes++ << 8;
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u));
    }
    return crc;
}

static void put_u16(uint8_t *bytes, uint16_t value)
{
    bytes[0] = (uint8_t)value;
    bytes[1] = (uint8_t)(value >> 8);
}

static uint16_t get_u16(const uint8_t *bytes)
{
    return (uint16_t)((unsigned)bytes[0] | (unsigned)bytes[1] << 8);
}

void heavy_link_encode(const HeavyLinkMessage *msg, uint8_t bytes[HEAVY_FRAME_SIZE])
{
    bytes[0] = 0xa5;
    bytes[1] = 0x5a;
    bytes[2] = 2;
    bytes[3] = msg->type;
    bytes[4] = msg->flags;
    bytes[5] = msg->sequence;
    for (unsigned i = 0; i < 4; ++i)
        put_u16(bytes + 6 + i * 2, (uint16_t)msg->values[i]);
    bytes[14] = msg->yaw_status;
    bytes[15] = 0;
    put_u16(bytes + 16, heavy_link_crc(bytes + 2, 14));
}

static bool decode(const uint8_t *bytes, HeavyLinkMessage *msg)
{
    if (bytes[2] != 2 || bytes[15] || get_u16(bytes + 16) != heavy_link_crc(bytes + 2, 14))
        return false;
    HeavyLinkMessage decoded = {.type = bytes[3], .flags = bytes[4],
                               .sequence = bytes[5], .yaw_status = bytes[14]};
    for (unsigned i = 0; i < 4; ++i)
        decoded.values[i] = (int16_t)get_u16(bytes + 6 + i * 2);

    if (decoded.type == HEAVY_LINK_COMMAND) {
        const unsigned modes = decoded.flags & (HEAVY_LINK_DRIVE | HEAVY_LINK_YAW);
        if ((decoded.flags & ~7u) || (modes && !(decoded.flags & HEAVY_LINK_ENABLE)) || modes == 6u)
            return false;
        for (unsigned i = 0; i < 4; ++i)
            if (decoded.values[i] < -HEAVY_AXIS_FULL || decoded.values[i] > HEAVY_AXIS_FULL)
                return false;
    } else if (decoded.type != HEAVY_LINK_STATUS || (decoded.flags & ~31u)) {
        return false;
    }
    *msg = decoded;
    return true;
}

bool heavy_link_byte(HeavyLinkParserV2 *parser, uint8_t byte, HeavyLinkMessage *msg)
{
    if (!parser->used && byte != 0xa5) return false;
    if (parser->used == 1 && byte != 0x5a) {
        parser->used = byte == 0xa5 ? 1u : 0u;
        return false;
    }
    parser->bytes[parser->used++] = byte;
    if (parser->used < HEAVY_FRAME_SIZE) return false;
    parser->used = 0;
    if (decode(parser->bytes, msg)) return true;

    for (unsigned i = 1; i < HEAVY_FRAME_SIZE; ++i) {
        if (parser->bytes[i] != 0xa5) continue;
        if (i + 1 != HEAVY_FRAME_SIZE && parser->bytes[i + 1] != 0x5a) continue;
        parser->used = HEAVY_FRAME_SIZE - i;
        memmove(parser->bytes, parser->bytes + i, parser->used);
        break;
    }
    return false;
}

void heavy_link_set_yaw_angle(HeavyLinkMessage *msg, int32_t mrad)
{
    msg->values[0] = (int16_t)mrad;
    msg->values[1] = (int16_t)((uint32_t)mrad >> 16);
}

int32_t heavy_link_yaw_angle(const HeavyLinkMessage *msg)
{
    return (int32_t)((uint32_t)(uint16_t)msg->values[0] | (uint32_t)(uint16_t)msg->values[1] << 16);
}
