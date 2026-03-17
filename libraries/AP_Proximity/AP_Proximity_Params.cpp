#include "AP_Proximity_Params.h"

// table of user settable parameters
const AP_Param::GroupInfo AP_Proximity_Params::var_info[] = {

    // 0 should not be used

    // @Param: _TYPE
    // @DisplayName: Proximity type
    // @Description: What type of proximity sensor is connected
    // @Values: 0:None,7:LightwareSF40c,2:MAVLink,3:TeraRangerTower,4:RangeFinder,5:RPLidarA2,6:TeraRangerTowerEvo,8:LightwareSF45B,10:SITL,12:AirSimSITL,13:CygbotD1, 14:DroneCAN, 15:Scripting, 16:LD06, 17: MR72_CAN
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO_FLAGS("_TYPE",   1, AP_Proximity_Params, type, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: _ORIENT
    // @DisplayName: Proximity sensor orientation
    // @Description: Proximity sensor orientation
    // @Values: 0:Default,1:Upside Down
    // @User: Standard
    AP_GROUPINFO("_ORIENT", 2, AP_Proximity_Params, orientation, 0),

    // @Param: _YAW_CORR
    // @DisplayName: Proximity sensor yaw correction
    // @Description: Proximity sensor yaw correction
    // @Units: deg
    // @Range: -180 180
    // @User: Standard
    AP_GROUPINFO("_YAW_CORR", 3, AP_Proximity_Params, yaw_correction, 0),

    // @Param: _IGN_ANG1
    // @DisplayName: Proximity sensor ignore angle 1
    // @Description: Proximity sensor ignore angle 1
    // @Units: deg
    // @Range: 0 360
    // @User: Standard
    AP_GROUPINFO("_IGN_ANG1", 4, AP_Proximity_Params, ignore_angle_deg[0], 0),

    // @Param: _IGN_WID1
    // @DisplayName: Proximity sensor ignore width 1
    // @Description: Proximity sensor ignore width 1
    // @Units: deg
    // @Range: 0 127
    // @User: Standard
    AP_GROUPINFO("_IGN_WID1", 5, AP_Proximity_Params, ignore_width_deg[0], 0),

    // @Param: _IGN_ANG2
    // @DisplayName: Proximity sensor ignore angle 2
    // @Description: Proximity sensor ignore angle 2
    // @Units: deg
    // @Range: 0 360
    // @User: Standard
    AP_GROUPINFO("_IGN_ANG2", 6, AP_Proximity_Params, ignore_angle_deg[1], 0),

    // @Param: _IGN_WID2
    // @DisplayName: Proximity sensor ignore width 2
    // @Description: Proximity sensor ignore width 2
    // @Units: deg
    // @Range: 0 127
    // @User: Standard
    AP_GROUPINFO("_IGN_WID2", 7, AP_Proximity_Params, ignore_width_deg[1], 0),

    // @Param: _IGN_ANG3
    // @DisplayName: Proximity sensor ignore angle 3
    // @Description: Proximity sensor ignore angle 3
    // @Units: deg
    // @Range: 0 360
    // @User: Standard
    AP_GROUPINFO("_IGN_ANG3", 8, AP_Proximity_Params, ignore_angle_deg[2], 0),

    // @Param: _IGN_WID3
    // @DisplayName: Proximity sensor ignore width 3
    // @Description: Proximity sensor ignore width 3
    // @Units: deg
    // @Range: 0 127
    // @User: Standard
    AP_GROUPINFO("_IGN_WID3", 9, AP_Proximity_Params, ignore_width_deg[2], 0),

    // @Param: _IGN_ANG4
    // @DisplayName: Proximity sensor ignore angle 4
    // @Description: Proximity sensor ignore angle 4
    // @Units: deg
    // @Range: 0 360
    // @User: Standard
    AP_GROUPINFO("_IGN_ANG4", 10, AP_Proximity_Params, ignore_angle_deg[3], 0),

    // @Param: _IGN_WID4
    // @DisplayName: Proximity sensor ignore width 4
    // @Description: Proximity sensor ignore width 4
    // @Units: deg
    // @Range: 0 127
    // @User: Standard
    AP_GROUPINFO("_IGN_WID4", 11, AP_Proximity_Params, ignore_width_deg[3], 0),

    // @Param: _MIN
    // @DisplayName: Proximity minimum range
    // @Description: Minimum expected range for Proximity Sensor. Setting this to 0 will set value to manufacturer reported range.
    // @Units: m
    // @Range: 0 500
    // @User: Advanced
    AP_GROUPINFO("_MIN", 16, AP_Proximity_Params, min_m, 0.0f),

    // @Param: _MAX
    // @DisplayName: Proximity maximum range
    // @Description: Maximum expected range for Proximity Sensor. Setting this to 0 will set value to manufacturer reported range.
    // @Units: m
    // @Range: 0 500
    // @User: Advanced
    AP_GROUPINFO("_MAX", 17, AP_Proximity_Params, max_m, 0.0f),

    // @Param: _ADDR
    // @DisplayName: Bus address of sensor
    // @Description: The bus address of the sensor, where applicable. Used for the I2C and DroneCAN sensors to allow for multiple sensors on different addresses.
    // @Range: 0 127
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("_ADDR", 25, AP_Proximity_Params, address, 0),

    
    // @Param: ENB_FIL
    // @DisplayName: Enable filter for PRX
    // @Description: Enable filter for PRX
    // @Values: 0 1
    // @User: Standard
    AP_GROUPINFO("_EN_FLT", 31, AP_Proximity_Params, _enable_filter, true),

    // @Param: GLI_VAL
    // @DisplayName: Glitch value
    // @Description: Glitch value
    // @Values: 0 200.0
    // @User: Standard
    AP_GROUPINFO("_GLI_VAL", 32, AP_Proximity_Params, _glitch_val, 1.0f),

    // @Param: DIS_MIN
    // @DisplayName: Minimum distance 
    // @Description: Minimum distance in meter
    // @Values: 0 10
    // @User: Standard
    AP_GROUPINFO("_DIS_MIN", 33, AP_Proximity_Params, _min_dist, 2.0f),

    // @Param: DIS_MAX
    // @DisplayName: Maximum distance 
    // @Description: Maximum distance in meter
    // @Values: 0 10
    // @User: Standard
    AP_GROUPINFO("_DIS_MAX", 34, AP_Proximity_Params, _max_dist, 25.0f),

    // @Param: GLI_SAM
    // @DisplayName: Maximum glitch sample 
    // @Description: Maximum glitch sample
    // @Values: 0 100
    // @User: Standard
    AP_GROUPINFO("_GLI_SAM", 35, AP_Proximity_Params,_glitch_sample_no,3),

    // @Param: FOV_LIM
    // @DisplayName: FOV LIMIT for positive and negative sectors
    // @Description: FOV LIMIT for positive and negative sectors
    // @Values: 0 100
    // @User: Standard
    AP_GROUPINFO("_FOV_LIM", 36, AP_Proximity_Params,_fov_limit,40),

    // @Param: ENB_FIL
    // @DisplayName: Enable MAVG filter for PRX
    // @Description: Enable Moving Average filter for PRX
    // @Values: 0 1
    // @User: Standard
    AP_GROUPINFO("_EN_MAVG", 37, AP_Proximity_Params, _enable_mavg_filter, true),

    // @Param: EN_GLA1
    // @DisplayName: Glitch Angle when further than 5m from object
    // @Description: Glitch Angle when further than 5m from object
    // @Values: 0 10
    // @User: Standard
    AP_GROUPINFO("_GLA1", 38, AP_Proximity_Params, _glitch_angle, 5.6f),

    // @Param: EN_GLA2
    // @DisplayName: Glitch Angle when Closer than 5m from object
    // @Description: Glitch Angle when Closer than 5m from object, The Closer We get, the more the chances are that 
    //               object will cover the whole quadrant and it will be true data
    // @Values: 0 90
    // @User: Standard
    AP_GROUPINFO("_GLA2", 39, AP_Proximity_Params, _glitch_angle2, 90.0f),

    // @Param: EN_GLA2
    // @DisplayName: Glitch Angle Switching Distance
    // @Description: Distance at which Glitch_angle2 fov is used as primary glitch angle
    // @Values: 0 90
    // @User: Standard
    AP_GROUPINFO("_GLASWD", 40, AP_Proximity_Params, _glitch_angle_dist, 5.0f),

    // @Param: YAW_DEG
    // @DisplayName: Enable scope in moving direction
    // @Description: Distance at which Glitch_angle2 fov is used as primary glitch angle
    // @Values: 0 90
    // @User: Standard
    AP_GROUPINFO("_YAW_DEG", 41, AP_Proximity_Params, _yaw_degree, 5),
    
    // @Param: YAW_CT
    // @DisplayName: Enable scope in moving direction
    // @Description: Distance at which Glitch_angle2 fov is used as primary glitch angle
    // @Values: 0 90
    // @User: Standard
    AP_GROUPINFO("_YAW_CT", 42, AP_Proximity_Params, _yaw_count, 25),
    
    // @Param: YAW_EN
    // @DisplayName: Enable scope in moving direction
    // @Description: Distance at which Glitch_angle2 fov is used as primary glitch angle
    // @Values: 0 90
    // @User: Standard
    AP_GROUPINFO("_YAW_EN", 43, AP_Proximity_Params, _yaw_enable, 1),

    AP_GROUPINFO("_Y_CORR_EN", 44, AP_Proximity_Params, _y_correction_enable, 1),

    AP_GROUPINFO("_M_PTS", 45, AP_Proximity_Params, _min_pts, 1),

    AP_GROUPINFO("_EPSLN", 46, AP_Proximity_Params, _epsilon, 1),

    // @Param: ATT_EN
    // @DisplayName: Enable filter for IRADAR
    // @Description: Enable filter for IRADAR
    // @Values: 0 1
    // @User: Standard
    AP_GROUPINFO("_ATT_EN", 47, AP_Proximity_Params, _att_enable, 1),


    AP_GROUPEND
};

AP_Proximity_Params::AP_Proximity_Params(void) {
    AP_Param::setup_object_defaults(this, var_info);
}
