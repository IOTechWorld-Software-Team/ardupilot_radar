#pragma once

#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>

#define PROXIMITY_MAX_IGNORE                4   // up to six areas can be ignored

class AP_Proximity_Params {

public:

    static const struct AP_Param::GroupInfo var_info[];

    AP_Proximity_Params(void);

    /* Do not allow copies */
    CLASS_NO_COPY(AP_Proximity_Params);

    AP_Int8 type;                                       // type of sensor
    AP_Int8 orientation;                                // orientation (e.g. right-side-up or upside-down)
    AP_Int16 yaw_correction;                            // yaw correction in degrees
    AP_Int16 ignore_angle_deg[PROXIMITY_MAX_IGNORE];    // angle (in degrees) of area that should be ignored by sensor (i.e. leg shows up)
    AP_Int8 ignore_width_deg[PROXIMITY_MAX_IGNORE];     // width of beam (in degrees) that should be ignored
    AP_Float max_m;                                     // maximum range in meters
    AP_Float min_m;                                     // minimum range in meters
    AP_Int8  address;                                   // proximity address (for AP_Periph CAN)


    AP_Int8  _enable_filter;        // Enable Filter
    AP_Int8  _enable_mavg_filter;   // Enable MAvg Filter
    AP_Float _glitch_val;           // Glitch distance in x
    AP_Float _glitch_angle;         // Glitch Angle allowed in degrees
    AP_Float _glitch_angle2;        // Glitch Angle allowed in degrees, when closer than 5m
    AP_Float _glitch_angle_dist;    // distance at which the _glitch_angle2 is used primarily as glitch angle
    AP_Float _max_dist;             //Maximum define distance
    AP_Float _min_dist;             //Minimum distance
    AP_Int8  _glitch_sample_no;     // Number of Glitch samples
    AP_Float _fov_limit;            //Fov limit for r21
    AP_Int8 _enable_scope;
    AP_Int8 _yaw_degree;
    AP_Int8 _yaw_count;
    AP_Int8 _yaw_enable;
    AP_Int8 _y_correction_enable;
    AP_Int8 _min_pts;
    AP_Int8 _epsilon;
    AP_Int8 _att_enable;
};
