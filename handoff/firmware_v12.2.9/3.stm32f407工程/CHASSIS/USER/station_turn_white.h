#ifndef STATION_TURN_WHITE_H
#define STATION_TURN_WHITE_H
#include "vehicle_tuning.h"
#include <math.h>
enum { STATION_WHITE_NONE, STATION_WHITE_WEST, STATION_WHITE_NORTH };
static inline unsigned StationTurnWhite(unsigned path, float x, float y)
{
    if ((path==3U || path==6U) && fabsf(x-FIELD_COARSE_X_MM)<0.01f &&
         fabsf(y-FIELD_COARSE_Y_MM)<0.01f) return STATION_WHITE_WEST;
    if ((path==4U || path==7U) && fabsf(x-FIELD_STORAGE_X_MM)<0.01f &&
         fabsf(y-FIELD_STORAGE_Y_MM)<0.01f) return STATION_WHITE_NORTH;
    return STATION_WHITE_NONE;
}
static inline int StationTurnWhiteBox(unsigned side, float x0, float y0, float x1, float y1)
{
    return (side==STATION_WHITE_WEST && x0==0.0f && y0==910.0f && x1==150.0f && y1==1490.0f) ||
           (side==STATION_WHITE_NORTH && x0==910.0f && y0==2250.0f && x1==1490.0f && y1==2400.0f);
}
static inline int StationTurnWhiteClear(unsigned side, float x, float y, float length, float width)
{
    const float radius=0.5f*hypotf(length,width);
    return (side==STATION_WHITE_WEST && x-150.0f>radius) ||
           (side==STATION_WHITE_NORTH && 2250.0f-y>radius);
}
#endif
