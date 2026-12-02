#include "heavy_link.h"

#include <assert.h>
#include <stdio.h>

static unsigned feed(HeavyLinkParserV2 *parser, const uint8_t *bytes,
                     unsigned size, HeavyLinkMessage *message)
{
    unsigned count = 0;
    for (unsigned i = 0; i < size; ++i)
        if (heavy_link_byte(parser, bytes[i], message)) ++count;
    return count;
}

int main(void)
{
    HeavyLinkParserV2 parser = {0};
    HeavyLinkMessage message;
    uint8_t wire[HEAVY_FRAME_SIZE];
    const uint8_t noise[] = {0xa5, 0xa5, 0, 0x5a};
    const HeavyLinkMessage drive = {
        .type = HEAVY_LINK_COMMAND, .flags = HEAVY_LINK_ENABLE | HEAVY_LINK_DRIVE,
        .sequence = 255, .values = {-1000, 1000, 312, 0},
    };
    assert(heavy_link_crc((const uint8_t *)"123456789", 9) == 0x29b1);
    heavy_link_encode(&drive, wire);
    assert(feed(&parser, noise, sizeof(noise), &message) == 0);
    assert(feed(&parser, wire, 5, &message) == 0);
    assert(feed(&parser, wire + 5, HEAVY_FRAME_SIZE - 5, &message) == 1);
    assert(message.sequence == 255 && message.flags == drive.flags);
    assert(message.values[0] == -1000 && message.values[1] == 1000 && message.values[2] == 312);

    wire[8] ^= 0x10;
    assert(feed(&parser, wire, sizeof(wire), &message) == 0);
    heavy_link_encode(&drive, wire);
    assert(feed(&parser, wire, 8, &message) == 0);
    assert(feed(&parser, wire, sizeof(wire), &message) == 1);

    HeavyLinkMessage disable = {.type = HEAVY_LINK_COMMAND};
    heavy_link_encode(&disable, wire);
    assert(feed(&parser, wire, sizeof(wire), &message) == 1);
    assert(message.sequence == 0 && message.flags == 0);
    disable.flags = HEAVY_LINK_DRIVE;
    heavy_link_encode(&disable, wire);
    assert(feed(&parser, wire, sizeof(wire), &message) == 0);
    disable.flags = HEAVY_LINK_ENABLE | HEAVY_LINK_YAW;
    disable.values[3] = 1001;
    heavy_link_encode(&disable, wire);
    assert(feed(&parser, wire, sizeof(wire), &message) == 0);

    HeavyLinkMessage status = {.type = HEAVY_LINK_STATUS, .flags = HEAVY_STATUS_YAW_FRESH,
                               .yaw_status = 0xa5, .values = {0, 0, 63, 31}};
    heavy_link_set_yaw_angle(&status, -70001);
    heavy_link_encode(&status, wire);
    assert(feed(&parser, wire, sizeof(wire), &message) == 1);
    assert(heavy_link_yaw_angle(&message) == -70001 && message.yaw_status == 0xa5);
    assert(message.values[2] == 63 && message.values[3] == 31);
    puts("PASS: board link frame, CRC, resync, command validation and j0 feedback");
    return 0;
}
