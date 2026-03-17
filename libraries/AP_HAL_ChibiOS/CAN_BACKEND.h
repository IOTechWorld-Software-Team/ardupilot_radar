#pragma once
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/utility/RingBuffer.h>
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
#include <functional>
#include "hal.h"
#include "ch.h"

class CAN_BACKEND
{
public:

    using FrameCallback = std::function<void(const AP_HAL::CANFrame&)>;

    void init(void);

    void loop(void);

    // add ROI frame to handle by the CAN_BACKEND, future improvment to add prameter support
    enum ROI_FRAME {
        IRADAR_FRONT = 0xD1,
        IRADAR_REAR = 0xE1,
        IRADAR_TERRAIN = 0xCF,
    };

    static CAN_BACKEND& get_singleton() {
        static CAN_BACKEND instance;
        return instance;
    }

    struct CriticalSectionLocker {
        CriticalSectionLocker()
        {
            chSysLock();
        }
        ~CriticalSectionLocker()
        {
            chSysUnlock();
        }
    };

    void push_frame(const AP_HAL::CANFrame& frame);
    void process_frame(const AP_HAL::CANFrame& frame);

    void set_rangefinder_callback(FrameCallback callback) {
       // CriticalSectionLocker lock;
        rangefinder_callback = callback;
    }

    void set_proximity_callback(FrameCallback callback) {
        //CriticalSectionLocker lock;
        proximity_callback = callback;
    }

    // void set_frame_callback(FrameCallback callback) { frame_callback = callback; }  // Set a callback for processing frames

    bool get_init_done() {
        return init_done;
    }
    
    uint64_t get_pop_count() const { return pop_count; } // Getter function
    uint64_t get_push_count() const { return push_count; } // Getter function
private:

    uint64_t pop_count=0;
    uint64_t push_count=0;
    uint8_t backup_index = 0;
    static constexpr size_t BufferSize = 20;
    ObjectBuffer<AP_HAL::CANFrame> frame_queue;

    // FrameCallback frame_callback = nullptr;  // Callback function for processing frames
    FrameCallback rangefinder_callback = nullptr;
    FrameCallback proximity_callback = nullptr;

    CAN_BACKEND();
    CAN_BACKEND(const CAN_BACKEND &other) = delete;
    CAN_BACKEND &operator=(const CAN_BACKEND&) = delete;
    bool init_done = false;

};
#endif