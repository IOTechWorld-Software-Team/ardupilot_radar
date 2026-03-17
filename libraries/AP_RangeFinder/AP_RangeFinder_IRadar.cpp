#include "AP_RangeFinder_config.h"

#if AP_RANGEFINDER_IRADAR_ENABLED

#include "AP_RangeFinder_IRadar.h"
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL_ChibiOS/CAN_BACKEND.h>
#include <AP_Notify/AP_Notify.h>

#define READ_TIMEOUT_MS     2500
#define BEAT_TIMEOUT_MS     5000     
#define IRADAR_TERRAIN      0xCF

extern const AP_HAL::HAL& hal;

AP_RangeFinder_IRadar::AP_RangeFinder_IRadar(RangeFinder::RangeFinder_State &_state, AP_RangeFinder_Params &_params):AP_RangeFinder_Backend(_state, _params)
{
    register_can_backend_callback();
}

bool AP_RangeFinder_IRadar::detect()
{
    return true;
}

void AP_RangeFinder_IRadar::register_can_backend_callback()
{
    #if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
    auto& can_backend = CAN_BACKEND::get_singleton();
    can_backend.set_rangefinder_callback([this](const AP_HAL::CANFrame& frame) {
        this->handle_frame(frame);
    });
    #endif
}

// update the state of the sensor
void AP_RangeFinder_IRadar::update(void)
{
    WITH_SEMAPHORE(_sem);

    if (get_reading(state.distance_m)) {
        // update range_valid state based on distance measured
        state.last_reading_ms = AP_HAL::millis();
        update_status();
    } else if (AP_HAL::millis() - state.last_reading_ms > READ_TIMEOUT_MS) {
        if (AP_HAL::millis() - last_heartbeat_ms > BEAT_TIMEOUT_MS) {
            // no heartbeat, must be disconnected
            set_status(RangeFinder::Status::NotConnected);
        } else {
            // Have heartbeat, just no data. Probably because this sensor doesn't output data when there is no relative motion infront of the radar.
            // This case has special pre-arm check handling
            set_status(RangeFinder::Status::NoData);
        }
    }
}

bool AP_RangeFinder_IRadar::get_reading(float &altitude_m)
{

    if(params.enable_filter == 1){
        if(!rfnd_new_data_flag){
            return false;
        }
    }
    else if(params.enable_filter == 2){
        if((!rfnd_new_data_flag) && (AP_Notify::flags.armed == false) && (last_heartbeat_ms > 0))
        {
            altitude_cm = last_alt;
        }
        else if((!rfnd_new_data_flag) && (AP_Notify::flags.armed == true)){
            return false;        
        }
        else if((!rfnd_new_data_flag) && (last_heartbeat_ms == 0))
        {
            return false;
        }
    }
    
    if((int8_t)params.enable_filter > 0){
        apply_glitch_filter(altitude_cm);
        altitude_m = (float)altitude_cm/100;
        last_alt = altitude_cm;
    }
    else{
        altitude_m = (float)altitude_cm/100;
    }
    rfnd_new_data_flag = false;
    return true;
}

bool AP_RangeFinder_IRadar::handle_frame(const AP_HAL::CANFrame& frame)
{
    WITH_SEMAPHORE(_sem);
    const uint16_t id = frame.id & AP_HAL::CANFrame::MaskStdID;
    if (id != IRADAR_TERRAIN) {
        return false;
    }
    uint32_t altitude = 0;

    altitude |= (frame.data[0]);
    altitude |= (frame.data[1] << 8);
    altitude |= (frame.data[2] << 16);
    altitude |= (frame.data[3] << 24);

    altitude_cm = (uint16_t)(altitude/10000);
    if(altitude_cm == 0)
    {
        altitude_cm = last_alt;
    }
    rfnd_new_data_flag = true;
    last_heartbeat_ms = AP_HAL::millis();
    return true;
}

//glitch filter
void AP_RangeFinder_IRadar::apply_glitch_filter(uint16_t &reading_cm)
{
    uint16_t current_reading = reading_cm; //backup current reading

    //disarm state filter
    if(AP_Notify::flags.armed == false){
        check_flag = true;
        if(reading_cm<=(uint16_t)params.glitch_cm ){
            if(params.enable_mov == 1){apply_Mov_average(reading_cm);}
            glitch_reading = reading_cm;
            return;
        }
        if(reading_cm >(uint16_t)params.glitch_cm ){
            reading_cm = (uint16_t)params.min_distance_cm;
            if(params.enable_mov == 1){apply_Mov_average(reading_cm);}
            glitch_reading = reading_cm;
            return;
        }
    }

    //compare takeoff throttle
    if((AP_Notify::flags.armed == true) && (check_flag== true)){
        uint16_t my_ch1 = hal.rcout->read((uint8_t)params.pwm_pin);
        if(my_ch1>(uint16_t)params.pwm_check){
            read_time_ms = AP_HAL::millis();
            check_flag = false;
        }
        else{
            if(reading_cm<=(uint16_t)params.glitch_cm ){
                if(params.enable_mov == 1){apply_Mov_average(reading_cm);}
                glitch_reading = reading_cm;
                return;
            }
            if(reading_cm >(uint16_t)params.glitch_cm ){
                reading_cm = (uint16_t)params.min_distance_cm;
                if(params.enable_mov == 1){apply_Mov_average(reading_cm);}
                glitch_reading = reading_cm;
                return;
            }
        }
    }

    if((AP_Notify::flags.armed == true) && (AP_HAL::millis() - read_time_ms <= (uint16_t)params.time_check)){
        
        if((glitch_reading - reading_cm) >= (uint16_t)params.glitch_cm ){
            //it means there is a positive glitch
            reading_cm = glitch_reading; //as of now we will send prev reading which is approved not be glitch will be sent to fc
            if(params.enable_mov == 1){apply_Mov_average(reading_cm);}
        }
        else if((reading_cm - glitch_reading) >= (uint16_t)params.glitch_cm){
            //it means we get a negative glitch
            reading_cm = glitch_reading; //as of now we will send prev reading which is approved not be glitch will be sent to fc
            if(params.enable_mov == 1){apply_Mov_average(reading_cm);}
        }
        else{
            //back up new glitch_reading and restore the original reading cm
            reading_cm = current_reading;
            glitch_reading = reading_cm;
            if(params.enable_mov == 1){apply_Mov_average(reading_cm);}
        }
        return;
    }


    if((glitch_reading - reading_cm) >= (uint16_t)params.glitch_cm ){
        //it means there is a positive glitch
        glitch_samples+= 1; //increment glitch sample
        reading_cm = glitch_reading; //as of now we will send prev reading which is approved not be glitch will be sent to fc
        if(abs(glitch_samples)!=(uint8_t)params.glitch_samples_num){
            if(params.enable_mov == 1){apply_Mov_average(reading_cm);}
        }
    }
    else if((reading_cm - glitch_reading) >= (uint16_t)params.glitch_cm){
        //it means we get a negative glitch
        glitch_samples-= 1; //decrement the glitch sample
        reading_cm = glitch_reading; //as of now we will send prev reading which is approved not be glitch will be sent to fc
        if(abs(glitch_samples)!=(uint8_t)params.glitch_samples_num){
            if(params.enable_mov == 1){apply_Mov_average(reading_cm);}
        }
    }
    else{
        //we don't get a glitch
        glitch_samples = 0; //reset glitch samples counter

        //back up new glitch_reading and restore the original reading cm
        reading_cm = current_reading;
        if(params.enable_mov == 1){apply_Mov_average(reading_cm);}
        glitch_reading = reading_cm;
    }

    if(abs(glitch_samples) >= (uint8_t)params.glitch_samples_num){
        glitch_samples = 0; //reset glitch samples counter

        //it means we get consistent glitch no need to change reading_cm as that is an actual data so restore the reading 
        reading_cm = current_reading;
        if(params.enable_mov == 1){apply_Mov_average(reading_cm);}
        glitch_reading = reading_cm;
    }

    return;
}
void AP_RangeFinder_IRadar::apply_Mov_average(uint16_t &reading_cm){

    if ((reading_cm > (int16_t)params.max_distance_cm) || (reading_cm < (int16_t)params.min_distance_cm)){
        return;
    }else{

        if(last_value_unstable){
            memset(mov_read,0,sizeof(mov_read));
            last_value_unstable = false;
        }

        uint16_t avg_value = 0;
        uint8_t avg_count = 0;
        uint8_t _sm_count = 24;
        if((uint8_t)params.sm_count<25){
            _sm_count = (uint8_t)params.sm_count;
        }
        if(Mov_sample>(_sm_count-1)){
            Mov_sample = 0;
        }
        mov_read[Mov_sample]= reading_cm;
        
        for(uint8_t i=0;i<_sm_count;i++){
            if(mov_read[i] != 0){
                avg_value = avg_value + mov_read[i];
                avg_count++;
            }
        }

        if(avg_count == 0){
            reading_cm = 0;
            return;
        }

        avg_value = avg_value/avg_count;
        reading_cm = avg_value;
        Mov_sample+=1;
        return;
    }
}
#endif 