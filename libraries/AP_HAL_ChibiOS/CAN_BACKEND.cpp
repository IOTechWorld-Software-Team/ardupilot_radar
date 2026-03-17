#include "CAN_BACKEND.h"
#include <GCS_MAVLink/GCS.h>
extern const AP_HAL::HAL& hal;
// CAN_BACKEND *CAN_BACKEND::_singleton;

CAN_BACKEND::CAN_BACKEND(): frame_queue(100)
{

}

void CAN_BACKEND::init(void)
{
    // init the thread
    // let's init the can_backend thread
    if (init_done) {
        return;
    }
    if (!hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&CAN_BACKEND::loop, void), "can_backend", 8192, AP_HAL::Scheduler::PRIORITY_CAN, 1)) {
        AP_HAL::panic("Failed to create CAN Backend thread");
        return;
    }
    init_done = true;
}

void CAN_BACKEND::loop(void)
{
    AP_HAL::CANFrame frame;
    AP_HAL::CANFrame bkp_frame[15];
    while (true)
    {   
        //bool pop = false;
        {
            backup_index = 0;
            CriticalSectionLocker lock;
            while (frame_queue.available()) {
                if (frame_queue.pop(frame)) {
                    bkp_frame[backup_index] = frame;
                    hal.scheduler->delay_microseconds(100);
                    // Increment backup_index
                    backup_index++;
                    if (backup_index >= 15) {
                        break;
                    }

                    pop_count++;
                }
            }
        }

        hal.scheduler->delay(8);
        for (uint8_t i{0}; i < backup_index; i++) {
            process_frame(bkp_frame[i]);
            hal.scheduler->delay_microseconds(100);
        }
        hal.scheduler->delay(8);
    }
}


void CAN_BACKEND::push_frame(const AP_HAL::CANFrame& frame) {
    if (frame_queue.push_force(frame)) {
        push_count++;
    }
}

void CAN_BACKEND::process_frame(const AP_HAL::CANFrame& frame) {
    
    uint16_t frame_id = frame.id & AP_HAL::CANFrame::MaskStdID;

    if((frame_id == IRADAR_FRONT) || (frame_id == IRADAR_REAR)) {
        // Process the frame
        if (proximity_callback != nullptr) {
            proximity_callback(frame); //Call Proximity Callback
        }
    }
    else if(frame_id == IRADAR_TERRAIN) {
        // Process the frame
        if (rangefinder_callback != nullptr) {
            rangefinder_callback(frame); //Call Rangefinder Callback
        }
    }
}