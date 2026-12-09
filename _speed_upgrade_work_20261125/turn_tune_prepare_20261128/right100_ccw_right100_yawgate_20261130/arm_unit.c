#include "chassis_odometry.h"

volatile uint32_t checks,failures,first_failure;
#define CHECK(x) do { ++checks; if (!(x)) { ++failures; if (!first_failure) first_failure=__LINE__; } } while (0)

static void begin(ChassisOdometry *od,float yaw,uint32_t stamp)
{
    ChassisOdometry_Init(od);
    ChassisOdometry_Yaw(od,yaw,stamp);
    od->based=1U;
}

void test_entry(void)
{
    ChassisOdometry od;
    begin(&od,10.338134765625f,14613U);
    ChassisOdometry_Yaw(&od,13.8427734375f,14633U);
    CHECK(od.rejected && od.status.continuity_lost);
    begin(&od,10.338134765625f,14613U);
    ChassisOdometry_YawAtRate(&od,13.8427734375f,14633U,280.0f);
    CHECK(!od.rejected && !od.status.continuity_lost && od.yaw.count==2U);
    ChassisOdometry_YawAtRate(&od,20.5f,14653U,280.0f);
    CHECK(od.rejected && od.status.continuity_lost);

    begin(&od,179.0f,100U);
    ChassisOdometry_YawAtRate(&od,-176.0f,120U,280.0f);
    CHECK(!od.rejected && od.yaw.points[1].value==184.0f);
    ChassisOdometry_YawAtRate(&od,-176.0f,120U,280.0f);
    CHECK(!od.rejected && od.yaw.count==2U);
    ChassisOdometry_YawAtRate(&od,-175.9f,120U,280.0f);
    CHECK(od.rejected);

    begin(&od,0.0f,100U);
    ChassisOdometry_YawAtRate(&od,1.0f,99U,280.0f);
    CHECK(od.rejected);
    begin(&od,0.0f,100U);
    ChassisOdometry_YawAtRate(&od,1.0f,500U,280.0f);
    CHECK(od.rejected);
    begin(&od,0.0f,100U);
    ChassisOdometry_YawAtRate(&od,180.1f,120U,280.0f);
    CHECK(od.rejected);
    begin(&od,0.0f,100U);
    ChassisOdometry_Yaw(&od,3.39f,120U);
    CHECK(!od.rejected);
    ChassisOdometry_Yaw(&od,6.80f,140U);
    CHECK(od.rejected);
}
