#ifndef ZONE2_FIXED_ROUTES_20261121_H
#define ZONE2_FIXED_ROUTES_20261121_H
#include "fusion_reference.h"

/* MATLAB R2020a visibility-graph candidates, 2026-11-21. Selected only after
 * existing swept geometry and continuous-corner checks. These are finite-candidate
 * shortest polylines, not a global smooth-trajectory/time optimum.
 * Runtime replaces each first/last point with measured actual/station terminal. */
typedef struct { uint8_t count; FusionPoint points[3]; } Zone2FixedRoute;
static const Zone2FixedRoute s_zone2_fixed_routes[2][ZONE2_NAV_LEGS]={
    {
        {2,{{2250.000000000f,150.000000000f},{1200.000000000f,300.000000000f},{0.0f,0.0f}}}, /* leg 1, 1060.660 mm, padding 2 mm */
        {3,{{1200.000000000f,300.000000000f},{2026.450172796f,359.305095518f},{2120.000000000f,1280.000000000f}}}, /* leg 2, 1722.302 mm, padding 40 mm */
        {3,{{2120.000000000f,1280.000000000f},{1200.000000000f,1200.000000000f},{340.000000000f,1200.000000000f}}}, /* leg 3/6, centerline y=1200 */
        {2,{{336.500000000f,1170.000000000f},{1170.000000000f,2092.000000000f},{0.0f,0.0f}}}, /* leg 4: corner generated from measured departure X and terminal Y. */
        {3,{{1170.000000000f,2092.000000000f},{2120.000000000f,2120.000000000f},{2120.000000000f,1280.000000000f}}}, /* leg 5, 1727.894 mm, padding 80 mm */
        {3,{{2120.000000000f,1280.000000000f},{1200.000000000f,1200.000000000f},{340.000000000f,1200.000000000f}}}, /* leg 3/6, centerline y=1200 */
        {2,{{336.500000000f,1170.000000000f},{1170.000000000f,2092.000000000f},{0.0f,0.0f}}}, /* leg 7: corner generated from measured departure X and terminal Y. */
        {3,{{1170.000000000f,2092.000000000f},{2120.000000000f,2120.000000000f},{2250.000000000f,150.000000000f}}}, /* leg 8: outer-side via; measured/configured endpoints supplied at runtime. */
    },
    {
        {2,{{150.000000000f,150.000000000f},{1200.000000000f,300.000000000f},{0.0f,0.0f}}}, /* leg 1, 1060.660 mm, padding 2 mm */
        {3,{{1200.000000000f,300.000000000f},{2026.450172796f,240.000000000f},{2120.000000000f,1280.000000000f}}}, /* leg 2, 1722.302 mm, padding 40 mm */
        {3,{{2120.000000000f,1280.000000000f},{1200.000000000f,1200.000000000f},{340.000000000f,1200.000000000f}}}, /* leg 3/6, centerline y=1200 */
        {2,{{336.500000000f,1170.000000000f},{1170.000000000f,2092.000000000f},{0.0f,0.0f}}}, /* leg 4: corner generated from measured departure X and terminal Y. */
        {3,{{1170.000000000f,2092.000000000f},{2120.000000000f,2120.000000000f},{2120.000000000f,1280.000000000f}}}, /* leg 5, 1727.894 mm, padding 80 mm */
        {3,{{2120.000000000f,1280.000000000f},{1200.000000000f,1200.000000000f},{340.000000000f,1200.000000000f}}}, /* leg 3/6, centerline y=1200 */
        {2,{{336.500000000f,1170.000000000f},{1170.000000000f,2092.000000000f},{0.0f,0.0f}}}, /* leg 7: corner generated from measured departure X and terminal Y. */
        {3,{{1170.000000000f,2092.000000000f},{280.000000000f,2120.000000000f},{150.000000000f,150.000000000f}}}, /* leg 8: outer-side via; measured/configured endpoints supplied at runtime. */
    },
};
#endif
