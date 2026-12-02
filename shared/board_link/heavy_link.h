#ifndef HEAVY_LINK_H
#define HEAVY_LINK_H

#include <stdbool.h>
#include <stdint.h>

enum {
    HEAVY_FRAME_SIZE = 18,
    HEAVY_LINK_PERIOD = 10,
    HEAVY_LINK_TIMEOUT = 60,
    HEAVY_AXIS_FULL = 1000,
    HEAVY_LINK_COMMAND = 1,
    HEAVY_LINK_STATUS = 2,
    HEAVY_LINK_ENABLE = 1u,
    HEAVY_LINK_DRIVE = 2u,
    HEAVY_LINK_YAW = 4u,
    HEAVY_STATUS_YAW_FRESH = 1u,
    HEAVY_STATUS_YAW_ACTIVE = 2u,
    HEAVY_STATUS_DRIVE_ACTIVE = 4u,
    HEAVY_STATUS_SUPPORT_ACTIVE = 8u,
    HEAVY_STATUS_COMMAND_FRESH = 16u,
};

typedef struct {
    uint8_t type, flags, sequence;
    /* Command: forward, lateral, turn, j0 (all in thousandths of full stick).
       Status: j0 angle in mrad (32-bit, low word first), wheel and DM fresh masks. */
    int16_t values[4];
    uint8_t yaw_status;
} HeavyLinkMessage;

typedef struct {
    uint8_t bytes[HEAVY_FRAME_SIZE];
    unsigned used;
} HeavyLinkParserV2;

void heavy_link_encode(const HeavyLinkMessage *msg, uint8_t bytes[HEAVY_FRAME_SIZE]);
bool heavy_link_byte(HeavyLinkParserV2 *parser, uint8_t byte, HeavyLinkMessage *msg);
uint16_t heavy_link_crc(const uint8_t *bytes, unsigned size);
void heavy_link_set_yaw_angle(HeavyLinkMessage *msg, int32_t mrad);
int32_t heavy_link_yaw_angle(const HeavyLinkMessage *msg);

#endif
