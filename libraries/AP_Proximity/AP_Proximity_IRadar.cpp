/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.
   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.
   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
   Author:- Ayush Raman
 */
#include "AP_Proximity_IRadar.h"
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
#include <AP_HAL/AP_HAL.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_AHRS/AP_AHRS.h>
#include <AP_HAL_ChibiOS/CAN_BACKEND.h>
#include <math.h>
#include <AP_HAL/utility/sparse-endian.h>
#include <GCS_MAVLink/GCS.h>
#include "AP_Proximity_Params.h"
#include <AP_Notify/AP_Notify.h>
#include <AP_RangeFinder/AP_RangeFinder_Backend.h>
#include <AP_RangeFinder/AP_RangeFinder.h>
#include <AP_Logger/AP_Logger.h>
#if HAL_MAX_CAN_PROTOCOL_DRIVERS

#define PROXIMITY_IRADAR_CAN_TIMEOUT_MS         500
#define IR_FRONT                                0xD1
#define IR_REAR                                 0xE1
 
extern const AP_HAL::HAL& hal;

AP_Proximity_IRadar_CAN::AP_Proximity_IRadar_CAN(AP_Proximity &_frontend, AP_Proximity::Proximity_State &_state, AP_Proximity_Params &_param) :
    AP_Proximity_Backend(_frontend, _state, _param)
{
    register_can_backend_callback();
    initGlitchFilter(&filterFront);
    initGlitchFilter(&filterBack);
}
//Initialize count of valid readings
void AP_Proximity_IRadar_CAN::initGlitchFilter(GlitchFilter *filter) {  
    
    filter->count = 0;

    for(int i = 0; i < BUFFER_SIZE; i++) {
        filter->buffer[i].glitch_dis = 0.0;
        filter->buffer[i].glitch_ang = 0.0;
        filter->buffer[i].timestamp = 0;
    }
}

void AP_Proximity_IRadar_CAN::update(void)
{
    WITH_SEMAPHORE(_sem);

    if ((AP_HAL::millis() - last_rear_update_ms > PROXIMITY_IRADAR_CAN_TIMEOUT_MS) && (AP_HAL::millis() - last_front_update_ms > PROXIMITY_IRADAR_CAN_TIMEOUT_MS)) {
        set_status(AP_Proximity::Status::NoData);
    } else {
        set_status(AP_Proximity::Status::Good);
    }

    float pitch = degrees(AP::ahrs().get_pitch());
    //when pitch angle cross 10 degrees, pause communication with radar
    if (pitch > 15.0f || pitch < -15.0f) {
        //resume radar data communication after 200ms, once the position comtroller has stablilized the drone
        if (blk_rd - AP_HAL::millis() < 200) {
            _last_position_update = AP_HAL::millis();
        }
    } else {
        blk_rd = AP_HAL::millis();
    }
    
    Location currentLoc;
    float curBearing;
    if (!AP::ahrs().get_location(currentLoc)) {
        return;
    }
    //Get current position
    curBearing = AP::ahrs().yaw_sensor * 0.01f;
    
    float lat = currentLoc.lat * 0.0000001f;
    float lon = currentLoc.lng * 0.0000001f;
    uint8_t min_pts = params._min_pts;
    uint8_t epsilon = params._epsilon;

    //send position data to the radar
    uint32_t now = AP_HAL::millis();
    if (now - _last_position_update > 30) {
        send_lat_lon((float)lat, (float)lon, (float)curBearing, (uint8_t)min_pts, (uint8_t)epsilon);
        _last_position_update = now;
    }
}

void AP_Proximity_IRadar_CAN::send_lat_lon(float latitude, float longitude, float curBearing, uint8_t min_pts, uint8_t epsilon){
    
    int32_t lat = latitude * 1000000;
    int32_t lon = longitude * 1000000;

    //Generate packets
    uint8_t data[8];
    uint8_t heading[4];
    uint16_t bear = (float)curBearing * 100;

    data[0] = ((int32_t)lat >> 24) & 0xFF;
    data[1] = ((int32_t)lat >> 16)& 0xFF;
    data[2] = ((int32_t)lat >> 8) & 0xFF;
    data[3] = ((int32_t)lat & 0xFF);
    data[4] = ((int32_t)lon >> 24) & 0xFF;
    data[5] = ((int32_t)lon >> 16) & 0xFF;
    data[6] = ((int32_t)lon >> 8) & 0xFF;
    data[7] = ((int32_t)lon & 0xFF); 

    heading[0] = (bear >> 8) & 0xFF;
    heading[1] = bear & 0xFF;
    heading[2] = min_pts & 0xFF;
    heading[3] = epsilon & 0xFF;

    AP_HAL::CANFrame lat_lon_frame((uint32_t) 0xAFF | lat_lon_frame.FlagEFF, data, (uint8_t)8);
    AP_HAL::CANFrame heading_frame((uint32_t) 0xAEF | heading_frame.FlagEFF, heading, (uint8_t)4);
    
    uint64_t tx_deadline = 1000;
    int16_t success_frame1 = hal.can[0]->send(lat_lon_frame, tx_deadline, 0);
    if (success_frame1 != 1) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Failed to send lat/lon frame");
    }

    int16_t success_frame2 = hal.can[0]->send(heading_frame, tx_deadline, 0);
    if (success_frame2 != 1) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "Failed to send heading frame");
    }
}
bool AP_Proximity_IRadar_CAN::handle_frame(const AP_HAL::CANFrame& frame)
{
    WITH_SEMAPHORE(_sem);
    
    const uint16_t id = frame.id & AP_HAL::CANFrame::MaskStdID;
    if ((id != IR_FRONT) && (id != IR_REAR)) {
        return false;
    }

    Vector2i coordi;
    float distance = 0;
    float angle_degree = 0;
    uint32_t lat = 0;
    uint32_t lon = 0;
    double latd = 0.0;
    double lond = 0.0;
    double curlatd;
    double curlond;
    float curlat;
    float curlon;
    uint16_t alt = 0;
    float _max_fov_range = 0;
    float _min_fov_range = 0;
    float _mid_fov_range1 = 0;
    float _mid_fov_range2 = 0;
    float _true_angle;
    bool use_front = false;
    bool use_back = false;
    bool att_low = false;
    // exit immediately if no rangefinder object
    const RangeFinder *rngfnd = AP::rangefinder();
    if (rngfnd == nullptr) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Failed to get rangefinder object");
        return false;
    }
    //look through all rangefinders
    for (uint8_t i=0; i < rngfnd->num_sensors(); i++) {
        AP_RangeFinder_Backend *sensor = rngfnd->get_backend(i);
        if (sensor == nullptr) {
            continue;
        }
        if (sensor->has_data()) {
            // check for horizontal range finders
            if (sensor->orientation() == ROTATION_PITCH_270) {
                alt = sensor->distance() * 100.0f;
            }
        }
    }

    lat |= (frame.data[0]);
    lat |= (frame.data[1] << 8);
    lat |= (frame.data[2] << 16);
    lat |= (frame.data[3] << 24);
    lon |= (frame.data[4]);
    lon |= (frame.data[5] << 8);
    lon |= (frame.data[6] << 16);
    lon |= (frame.data[7] << 24);

    latd = (lat * 0.000001);
    lond = (lon * 0.000001); 

    Location current_loc;
    if (!AP::ahrs().get_location(current_loc)) {
        //return false;
    }

    if(params._att_enable == 2) {
        curlatd = 22.463534;
        curlond = 77.434532;
    } else {
        curlatd = current_loc.lat * 0.0000001;
        curlond = current_loc.lng * 0.0000001;
    }

    curlat = (float)curlatd;
    curlon = (float)curlond;

    if (!lat && !lon) {
        distance = 0.0f;
        angle_degree = 0.0f;
    } else {
        distance = findDistance(curlatd, curlond, latd, lond);
        angle_degree = findBearing(curlatd, curlond, latd, lond);
    }
    float curBearing = (AP::ahrs().yaw_sensor * 0.01f);

    if (id == IR_REAR) {
        curBearing += 180.0f; 
        if (curBearing >= 360.0f) {
            curBearing -= 360.0f;
        }
    }

    float relative_angle = angle_degree - curBearing;
    if (relative_angle < 0.0) {
        relative_angle += 360.0;
    }
    angle_degree = relative_angle;

    float _log_dis = distance;
    float _log_angle = angle_degree;
    

    if (params._att_enable) {
        if ((alt != 0 && alt < 200) && (AP_Notify::flags.armed == true)) {
            att_low = true;
            // AP::notify().set_flag(AP_Notify::Flag::IR_Radar);/
            distance = 0.0f;
            angle_degree = 0.0f;
        }
    }
    if (params._enable_filter) {
        bool glitch = false;
        if (id == IR_FRONT) {
            glitch = isGlitch(&filterFront, distance, angle_degree);
        } else if(id == IR_REAR) {
            glitch = isGlitch(&filterBack, distance, angle_degree);
        }
                
        if (glitch) {
            distance = 0.0f;
            angle_degree = 0.0f;
        }
    }

    if (params._enable_filter == 2) {
        radome_noise_filter(id, distance, angle_degree);
    }


    float _log_dis_f = 0;
    float _log_angle_f = 0;
    float _distance;
    float _angle;
    switch (id) {
    case IR_FRONT: {

        
        _log_dis_f = distance;
        _log_angle_f = angle_degree;

        _max_fov_range = params._fov_limit;
        _min_fov_range = 360.0f - params._fov_limit;
        _mid_fov_range1 = 360.0f;
        _mid_fov_range2 = 0.0f;
        last_front_update_ms = AP_HAL::millis();
        break;
    }
    case IR_REAR: {
        _log_dis_f = distance;
        _log_angle_f = angle_degree; 
        angle_degree += 180.0f;
        angle_degree = wrap_360(angle_degree);
        _max_fov_range = 180.0f + params._fov_limit;
        _min_fov_range = 180.0f - params._fov_limit;
        _mid_fov_range1 = 180.0f;
        _mid_fov_range2 = 180.0f;
        last_rear_update_ms = AP_HAL::millis();
        break;
    }
    }

    if ((((distance > params._min_dist) && (distance < params._max_dist)) && 
         ((angle_degree >= _min_fov_range && angle_degree < _mid_fov_range1) || 
          (angle_degree >= _mid_fov_range2 && angle_degree <= _max_fov_range)))) {
                _distance = distance;
                _angle = angle_degree;
                _true_angle = angle_degree;
    }
    else{
        _distance = 0.0f;
        _angle = 0.0f;
        _true_angle = 0.0f;
    }
    if (ignore_reading(angle_degree, distance)) {
        use_front = true;
        use_back = true;
    }

//log parameters
    if(id == IR_FRONT){

        AP::logger().Write("IRF", "TimeUS,Dis,ang,Tang,Rd,Ra,fd,fa,lat,lon,UF,ATT_L,LA,LN", "QfffffffffBBff",
                            AP_HAL::micros64(),
                            _distance,
                            _angle,
                            _true_angle,
                            _log_dis,
                            wrap_360(_log_angle),
                            _log_dis_f,
                            wrap_360(_log_angle_f),
                            lat,
                            lon,
                            use_front,
                            att_low,
                            curlat,
                            curlon
        );
    }
    else if(id == IR_REAR){
        AP::logger().Write("IRB", "TimeUS,Dis,ang,Tang,Rd,Ra,fd,fa,lat,lon,UB,ATT_L,LA,LN", "QfffffffffBBff",
                            AP_HAL::micros64(),
                            _distance,
                            _angle,
                            _true_angle,
                            _log_dis,
                            wrap_360(_log_angle),
                            _log_dis_f,
                            wrap_360(_log_angle_f),
                            lat,
                            lon,
                            use_back,
                            att_low,
                            curlat,
                            curlon
        );

    }

    if (use_front) {
        return false;
    }

    const AP_Proximity_Boundary_3D::Face face = frontend.boundary.get_face(angle_degree);
    _temp_boundary.add_distance(face, angle_degree, distance);
    database_push(angle_degree, distance);
    _temp_boundary.update_3D_boundary(state.instance, frontend.boundary);
    _temp_boundary.reset();
    return true;
}

void AP_Proximity_IRadar_CAN::register_can_backend_callback()
{
    #if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
    auto& can_backend = CAN_BACKEND::get_singleton();
    can_backend.set_proximity_callback([this](const AP_HAL::CANFrame& frame) {
        this->handle_frame(frame);
    });
    #endif
}

void AP_Proximity_IRadar_CAN::radome_noise_filter(uint16_t id, float &distance, float &angle_degree)
{
    if (id == IR_FRONT) {
        if (is_zero(last_dis_f)) {
            last_dis_f = distance;
        }
        if (distance > 23.0 && distance < 26.0) {
            if (last_dis_f < distance) {
                distance = 0.0f;
                angle_degree = 0.0f;
            } else if (last_dis_f > 24.0 && last_dis_f < 26.0) {
                distance = 0.0f;
                angle_degree = 0.0f;
            } else {
                last_dis_f = distance;
            }
        } else {
            last_dis_f = distance;
        }
    }
    if (id == IR_REAR) {
        if (is_zero(last_dis_b)) {
            last_dis_b = distance;
        }
        if (distance > 23.0 && distance < 26.0) {
            if(last_dis_b < distance) {
                distance = 0.0f;
                angle_degree = 0.0f;
            } else if (last_dis_b > 24.0 && last_dis_b < 26.0) {
                distance = 0.0f;
                angle_degree = 0.0f;
            } else {
                last_dis_b = distance;
            }
        } else{ 
            last_dis_b = distance;
        }
    }
}
/*
    Glitch Filter 
*/
bool AP_Proximity_IRadar_CAN::isGlitch(GlitchFilter *filter, float distance, float angle_degree)
{
    for (int i = 0; i < BUFFER_SIZE; i++) {
        if((fabs(distance - filter->buffer[i].glitch_dis) <= DISTANCE_THRESHOLD) && (fabs(angle_degree - filter->buffer[i].glitch_ang) <= ANGLE_THRESHOLD) && (fabs(AP_HAL::millis() - filter->buffer[i].timestamp) <= TIMEOUT_THRESHOLD)){
            return 0; //Not a Glitch 
        }
    }

    //fill the buffer until it's full
    if (filter->count < BUFFER_SIZE) {
        filter->buffer[filter->count].glitch_dis = distance;
        filter->buffer[filter->count].glitch_ang = angle_degree;
        filter->buffer[filter->count].timestamp = AP_HAL::millis();
        filter->count++;
        return 0;
    } else {
        //Replace the oldest reading in the buffer
        filter->buffer[filter->count % 5].glitch_dis = distance;
        filter->buffer[filter->count % 5].glitch_ang = angle_degree;
        filter->buffer[filter->count % 5].timestamp = AP_HAL::millis();
        filter->count++;
        return 1; //Glitch detected
    }
}
/*
    Calculate distance from latitude & longitude
*/
float AP_Proximity_IRadar_CAN::findDistance(double lat1, double lon1, double lat2, double lon2)
{
    double lat1Rad = lat1 * M_PI / 180.0f;
    double lon1Rad = lon1 * M_PI / 180.0f;
    double lat2Rad = lat2 * M_PI / 180.0f;
    double lon2Rad = lon2 * M_PI / 180.0f;

    double dLat = lat2Rad - lat1Rad;
    double dLon = lon2Rad - lon1Rad;

    double a = sinf(dLat / 2.0f) * sinf(dLat / 2.0f) + cosf(lat1Rad) * cosf(lat2Rad) * sinf(dLon / 2.0f) * sinf(dLon / 2.0f);
    double c = 2.0f * atan2f(sqrtf(a), sqrtf(1.0f - a));

    float distance = (EARTH_RADIUS * c);

    return distance;
}
/*
    Find bearing of the target from the latitude and longitude data of the target
*/
float AP_Proximity_IRadar_CAN::findBearing(double lat1, double lon1, double lat2, double lon2)
{
    //Convert latitude and longitude from degrees to radians
    double lat1Rad = lat1 * M_PI / 180.0f;
    double lon1Rad = lon1 * M_PI / 180.0f;
    double lat2Rad = lat2 * M_PI / 180.0f;
    double lon2Rad = lon2 * M_PI / 180.0f;

    // Calculate differences bearing
    double dLon = lon2Rad - lon1Rad;

    //Calculate initial bearing
    double x = sinf(dLon) * cosf(lat2Rad);
    double y = cosf(lat1Rad) * sinf(lat2Rad) - sinf(lat1Rad) * cosf(lat2Rad) * cosf(dLon);
    double bearing = atan2f(x,y);

    //Convert bearing from radians to degrees
    bearing = fmodf((bearing * 180.0f / M_PI + 360.0f), 360.0f);

    return (float)bearing;
}
#endif
#endif // HAL_MAX_CAN_PROTOCOL_DRIVERS