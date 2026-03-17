#pragma once

#include "AP_Proximity.h"
#include "AP_Proximity_Backend.h"
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
#if HAL_MAX_CAN_PROTOCOL_DRIVERS
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/CANIface.h>
#include <AP_HAL_ChibiOS/CANFDIface.h>
#define PROXIMITY_IR_TIMEOUT_MS         500 
#define GLITCH_X_M                      5.4f   
#define GLITCH_Y_M                      5.4f
#define ENABLE_GLITCH_FILTER            0
#define GLITCH_SAMPLE_NO                3
#define PI                              3.141592654f
#define MAX_SECTOR_TIMEOUT              150
#define MODE_LOITER                     5
#define MODE_BRAKE                      17
#define BUFFER_SIZE                     5
#define DISTANCE_THRESHOLD              5
#define ANGLE_THRESHOLD                 20
#define TIMEOUT_THRESHOLD               1500

class AP_Proximity_IRadar_CAN : public AP_Proximity_Backend
{
public:
    AP_Proximity_IRadar_CAN(AP_Proximity &_frontend, AP_Proximity::Proximity_State &_state, AP_Proximity_Params& _params);
    void update(void) override;
    bool handle_frame(const AP_HAL::CANFrame& frame);

    static const struct AP_Param::GroupInfo var_info[];
    float distance_max() const override { return 100.0f; }
    float distance_min() const override { return 0.20f; }
    float findDistance(double lat1, double lon1, double lat2, double lon2);
    float findBearing(double lat1, double lon1, double lat2, double lon2);

    typedef struct {
        float glitch_dis;
        float glitch_ang;
        uint32_t timestamp;
    } Reading;

    typedef struct {
        Reading buffer[BUFFER_SIZE];
        int count; 
    } GlitchFilter;

    GlitchFilter filterFront, filterBack;

    void initGlitchFilter(GlitchFilter *filter);
    bool isGlitch(GlitchFilter *filter, float distance, float angle);
    void send_lat_lon(float latitude, float longitude, float curBearing, uint8_t min_pts, uint8_t epsilon);
    void radome_noise_filter(uint16_t id, float &distance, float &angle_degree);

private:
    void register_can_backend_callback();

    uint32_t _object_count;
    uint32_t _current_object_index;
    uint32_t last_update_ms;
    uint32_t last_front_update_ms;
    uint32_t last_rear_update_ms;

    uint32_t now_ms; 
    uint32_t _last_position_update;
    uint32_t debugtime;
    uint32_t blk_rd;
    float last_dis_f = 0.0;
    float last_dis_b = 0.0;
    const float EARTH_RADIUS = 6371000.0f;

    AP_Proximity_Temp_Boundary _temp_boundary;
};
#endif
#endif