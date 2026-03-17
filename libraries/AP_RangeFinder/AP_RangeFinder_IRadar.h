#pragma once
#include "AP_RangeFinder_config.h"
#include "AP_RangeFinder.h"
#include "AP_RangeFinder_Backend.h"
#if AP_RANGEFINDER_IRADAR_ENABLED
#include "AP_RangeFinder_Backend_CAN.h"

class AP_RangeFinder_IRadar : public AP_RangeFinder_Backend{
public:

    AP_RangeFinder_IRadar(RangeFinder::RangeFinder_State &_state, AP_RangeFinder_Params &_params);

    static bool detect();

    void update(void) override;

    bool handle_frame(const AP_HAL::CANFrame& frame);

protected:

    MAV_DISTANCE_SENSOR _get_mav_distance_sensor_type() const override {
        return MAV_DISTANCE_SENSOR_RADAR;
    }

private:
    
    // get a reading
    bool get_reading(float &reading_m);
    void apply_Mov_average(uint16_t &reading_cm);
    void apply_glitch_filter(uint16_t &reading_cm);
    void register_can_backend_callback();

    uint16_t prev_dist_m = 0;
    uint32_t read_time_ms;
    bool check_flag = false;
    uint8_t Mov_Avg_Filter_Coeff = 67;
    uint32_t debugTime = 0;
    uint16_t glitch_reading;
    int8_t glitch_samples;
    uint16_t last_alt= 0;
    uint16_t altitude_cm = 0;
    uint32_t last_heartbeat_ms = 0;
    uint8_t Mov_sample = 0;
    uint16_t mov_read[25];
    bool last_value_unstable;
    bool rfnd_new_data_flag = 0;
};

#endif  // AP_RANGEFINDER_USD1_CAN_ENABLED