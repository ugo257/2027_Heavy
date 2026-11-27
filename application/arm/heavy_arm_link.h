#ifndef HEAVY_ARM_LINK_H
#define HEAVY_ARM_LINK_H

#include <stdbool.h>
#include <stdint.h>

#define HEAVY_LINK_FRAME_SIZE 11
#define HEAVY_LINK_PERIOD_MS 10u
#define HEAVY_LINK_TIMEOUT_MS 60u

enum {
    HEAVY_LINK_REQUEST = 1,
    HEAVY_LINK_REPLY = 2,
    HEAVY_LINK_STOP = 1u,
    HEAVY_LINK_DISABLE = 2u,
    HEAVY_LINK_STOPPED = 1u,
    HEAVY_LINK_DISABLED = 2u
};

typedef struct {
    uint8_t type, flags;
    uint32_t token;
} HeavyArmLinkFrame;

typedef struct {
    uint8_t bytes[HEAVY_LINK_FRAME_SIZE];
    unsigned used;
} HeavyArmLinkParser;

void heavy_arm_link_encode(const HeavyArmLinkFrame *frame,
                           uint8_t bytes[HEAVY_LINK_FRAME_SIZE]);
bool heavy_arm_link_byte(HeavyArmLinkParser *parser, uint8_t byte, HeavyArmLinkFrame *out);
bool heavy_arm_link_stop_ack(const HeavyArmLinkFrame *frame, uint32_t token,
                             uint32_t age_ms);

/* Chassis-side helper. Pass actual status from the chassis application only. */
typedef struct {
    HeavyArmLinkFrame request;
    uint32_t received_ms;
    bool valid;
} HeavyArmPeer;

void heavy_arm_peer_receive(HeavyArmPeer *peer, const HeavyArmLinkFrame *frame,
                            uint32_t now_ms);
uint8_t heavy_arm_peer_command(const HeavyArmPeer *peer, uint32_t now_ms);
bool heavy_arm_peer_reply(const HeavyArmPeer *peer, uint32_t now_ms,
                          bool stopped, bool disabled, HeavyArmLinkFrame *out);

#endif
