#ifndef STATION_VISION_WAIT_H
#define STATION_VISION_WAIT_H

#include <stdint.h>

#define STATION_VISION_WAIT_MS 2000U
#define STATION_VISION_LINK_FAULT 31U

typedef struct {
    uint32_t since_ms;
    uint32_t armed;
} StationVisionWait;

static void StationVisionWait_Reset(StationVisionWait *wait)
{
    wait->armed = 0U;
}

static void StationVisionWait_Observe(StationVisionWait *wait, uint32_t now)
{
    wait->since_ms = now;
    wait->armed = 1U;
}

static uint32_t StationVisionWait_Expired(StationVisionWait *wait, uint32_t now)
{
    if (!wait->armed)
        StationVisionWait_Observe(wait, now);
    return (uint32_t)(now - wait->since_ms) >= STATION_VISION_WAIT_MS;
}

#endif
