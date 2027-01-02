#!/usr/bin/env python
#
# Copyright (c) 2024 Numurus <https://www.numurus.com>.
#
# This file is part of nepi engine (nepi_engine) repo
# (see https://github.com/nepi-engine/nepi_engine)
#
# License: NEPI Engine repo source-code and NEPI Images that use this source-code
# are licensed under the "Numurus Software License",
# which can be found at: <https://numurus.com/wp-content/uploads/Numurus-Software-License-Terms.pdf>
#
# Redistributions in source code must retain this top-level comment block.
# Plagiarizing this software to sidestep the license obligations is illegal.
#
# Contact Information:
# ====================
# - mailto:nepi@numurus.com
#


# NEPI navigation utility functions include
# 1) NavPose request functions
# 2) NavPose conversion utility functions

import os
import numpy as np
try:
    import cupy as npa
except:
    import numpy as npa
from scipy.spatial.transform import Rotation as R
import math
import time
import tf
from pygeodesy.ellipsoidalKarney import LatLon
import copy

from geographic_msgs.msg import GeoPoint
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import Point, Pose, Quaternion
from nav_msgs.msg import Odometry

from nepi_interfaces.msg import NavPoseTrack

from nepi_interfaces.msg import NavPose
from nepi_interfaces.msg import NavPoseLocation, NavPoseHeading
from nepi_interfaces.msg import NavPoseOrientation, NavPosePosition
from nepi_interfaces.msg import NavPoseAltitude, NavPoseDepth
from nepi_interfaces.msg import NavPosePanTilt

from nepi_interfaces.msg import Transform
from nepi_interfaces.srv import NavPoseQuery, NavPoseQueryRequest, NavPoseQueryResponse

from nepi_sdk import nepi_sdk
from nepi_sdk import nepi_utils


logger = nepi_sdk.sdk_logger


# try and import geoid height calculation module and databases
GEOID_DATABASE_FILE='/mnt/nepi_storage/databases/geoids/egm2008-2_5.pgm' # Ignored if PyGeodesy module or Geoids Database is not available
FALLBACK_GEOID_HEIGHT_M = 0.0 # Ignored if if PyGeodesy module or Geoids Database are available
file_loaded = False
if os.path.exists(GEOID_DATABASE_FILE):
  try:
    import pygeodesy
    GEOID_DATABASE_FILE=GEOID_DATABASE_FILE
    logger.log_info("Loading Geoids Database from: " + GEOID_DATABASE_FILE)
    ginterpolator = pygeodesy.GeoidKarney(GEOID_DATABASE_FILE)
    file_loaded = True
  except Exception as e:
    logger.log_warn("Geoids database failed to import: " + str(e), throttle_s = 5.0)
if file_loaded is False:
  def ginterpolator(single_position):
    return FALLBACK_GEOID_HEIGHT_M



def get_navpose_publisher_namespaces():
    msg_type = 'nepi_interfaces/NavPose'
    return nepi_sdk.find_topics_by_msg(msg_type)

def get_navpose_comp_publisher_namespaces(name, topics_list = None, types_list = None):
    topic_list = []
    msg_list = []
    if name in NAVPOSE_MSG_DICT.keys():
      msg_str_list = list(NAVPOSE_MSG_DICT[name].keys())
      [topic_list,msg_list] = nepi_sdk.find_topics_by_msgs(msg_str_list, topics_list = topics_list, types_list = types_list)
    return topic_list,msg_list



###############
### NavPose Solution Components


NAVPOSE_COMPONENTS = ['location','heading','orientation','position','altitude','depth']

NAVPOSE_MSG_DICT = {
        'location': {
            'nepi_interfaces/NavPoseLocation': NavPoseLocation,
            'sensor_msgs/NavSatFix': NavSatFix,
            'geographic_msgs/GeoPoint': GeoPoint
        },
        'heading': {
            'nepi_interfaces/NavPoseHeading': NavPoseHeading,
            'nepi_interfaces/NavPoseOrientation': NavPoseOrientation,
            'nav_msgs/Odometry': Odometry,
            'geometry_msgs/Pose': Pose,
            'geometry_msgs/Quaternion': Quaternion
        },
        'orientation': {
            'nepi_interfaces/NavPoseOrientation': NavPoseOrientation,
            'nav_msgs/Odometry': Odometry,
            'geometry_msgs/Pose': Pose,
            'geometry_msgs/Quaternion': Quaternion
        },
        'position': {
            'nepi_interfaces/NavPosePosition': NavPosePosition,
            'nav_msgs/Odometry': Odometry, 
            'geometry_msgs/Pose': Pose,
            'geometry_msgs/Point ': Point
        },
        'altitude': {
            'nepi_interfaces/NavPoseAltitude': NavPoseAltitude,
            'sensor_msgs/NavSatFix': NavSatFix,
            'geographic_msgs/GeoPoint': GeoPoint
        },
        'depth': {
            'nepi_interfaces/NavPoseDepth': NavPoseDepth, 
            'sensor_msgs/NavSatFix': NavSatFix,
            'geographic_msgs/GeoPoint': GeoPoint      
        },
        'pan_tilt': {
            'nepi_interfaces/NavPosePanTilt': NavPosePanTilt
        }
    }


NAVPOSE_3D_FRAME_OPTIONS = ['base_frame','nepi_frame','sensor_frame','world_frame']
NAVPOSE_NAV_FRAME_OPTIONS = ['ENU','NED']
NAVPOSE_ALT_FRAME_OPTIONS = ['WGS84','AMSL'] # ['WGS84','AMSL','AGL','MSL','HAE','BAROMETER','UKNOWN']
NAVPOSE_DEPTH_FRAME_OPTIONS = ['DEPTH']

BLANK_NAVPOSE_INFO_DICT = {
        'frame_nav': 'ENU',
        'frame_alt': 'WGS84',
        'frame_depth': 'DEPTH'
    }

BLANK_HEADING_DATA_DICT = {
    'time_heading': 0.0,
    # Heading should be provided in Degrees True North
    'heading_deg': 0.0,
    'heading_deg_per_sec': 0.0,
    # Ground speed in the heading direction, meters per second
    'heading_m_per_sec': 0.0,
}

BLANK_POSITION_DATA_DICT = {
    'time_position': 0.0,
    # Position should be provided in Meters ENU (x,y,z) with x east, y north, and z up
    'x_m': 0.0,
    'y_m': 0.0,
    'z_m': 0.0,
    # Linear velocity in Meters per second ENU
    'x_m_per_sec': 0.0,
    'y_m_per_sec': 0.0,
    'z_m_per_sec': 0.0,
}

BLANK_ORIENTATION_DATA_DICT = {
    'time_orientation': 0.0,
    # Orientation should be provided in Degrees ENU. roll_deg and pitch_deg are
    # always REP-103 FLU body angles (roll about x forward, pitch about y left),
    # whatever frame_nav says; only yaw and position change between ENU and NED.
    'roll_deg': 0.0,
    'pitch_deg': 0.0,
    'yaw_deg': 0.0,
    # Angular rates in Degrees per second ENU
    'roll_deg_per_sec': 0.0,
    'pitch_deg_per_sec': 0.0,
    'yaw_deg_per_sec': 0.0,
}

BLANK_LOCATION_DATA_DICT = {
    'time_location': 0.0,
    # Location Lat,Long
    'latitude': 0.0,
    'longitude': 0.0,
    # Speed over ground, meters per second
    'location_m_per_sec': 0.0,
}

BLANK_ALTITUDE_DATA_DICT = {
    'time_altitude': 0.0,
    # Altitude should be provided in postivie meters WGS84
    'altitude_m': 0.0,
    # Vertical rate (altitude change), meters per second
    'altitude_m_per_sec': 0.0,
}

BLANK_DEPTH_DATA_DICT = {
    'time_depth': 0.0,
    # Depth should be provided in positive distance from surface in meters
    'depth_m': 0.0,
    # Depth rate (depth change), meters per second
    'depth_m_per_sec': 0.0,
}

BLANK_PAN_TILT_DATA_DICT = {
    'time_pan_tilt': 0.0,
    # Depth should be provided in positive distance from surface in meters
    'pan_deg': 0.0,
    'tilt_deg': 0.0
}



BLANK_TRANSFORM_DICT = {
    'source_ref_description': '',
    'end_ref_description': '',

    # Position should be provided in Meters in specified 3d frame (x,y,z) with x forward, y right/left, and z up/down
    'x_m': 0.0,
    'y_m': 0.0,
    'z_m': 0.0,

    'x_invert': False,
    'y_invert': False,
    'z_invert': False,
  
    # Orientation should be provided in Degrees in specified 3d frame
    'roll_deg': 0.0,
    'pitch_deg': 0.0,
    'yaw_deg': 0.0,

    'roll_invert': False,
    'pitch_invert': False,
    'yaw_invert': False,

    'heading_deg': 0.0,
    'heading_invert': False,


    'x_m_offset': 0.0,
    'y_m_offset': 0.0,
    'z_m_offset': 0.0,
    'roll_deg_offset': 0.0,
    'pitch_deg_offset': 0.0,
    'yaw_deg_offset': 0.0,
    'heading_deg_offset': 0.0,

}


BLANK_NAVPOSE_DICT = {
    'timestamp': 0,
    'navpose_frame': 'None',
    'navpose_description': 'None',
    'frame_nav': 'ENU',
    'frame_altitude': 'WGS84',
    'frame_depth': 'MSL',

    'geoid_height_meters': 0.0,

    'transform': copy.deepcopy(BLANK_TRANSFORM_DICT),

    'has_location': False,
    'time_location': 0.0,
    # Location Lat,Long
    'latitude': 0.0,
    'longitude': 0.0,
    # Speed over ground, meters per second
    'location_m_per_sec': 0.0,

    'has_heading': False,
    'time_heading': 0.0,
    # Heading should be provided in Degrees True North
    'heading_deg': 0.0,
    'heading_deg_per_sec': 0.0,
    # Ground speed in the heading direction, meters per second
    'heading_m_per_sec': 0.0,

    'has_position': False,
    'time_position': 0.0,
    # Position should be provided in Meters in specified 3d frame (x,y,z) with x forward, y right/left, and z up/down
    'x_m': 0.0,
    'y_m': 0.0,
    'z_m': 0.0,
    # Linear velocity in Meters per second in specified 3d frame
    'x_m_per_sec': 0.0,
    'y_m_per_sec': 0.0,
    'z_m_per_sec': 0.0,
    # Linear velocity validity, independent of has_position. A producer with a
    # real velocity sets it True; left False, x/y/z_m_per_sec go out as -999
    # whatever the position is doing.
    'has_velocity': False,
    'time_velocity': 0.0,

    'has_orientation': False,
    'time_orientation': 0.0,
    # Orientation should be provided in Degrees in specified 3d frame.
    # roll_deg and pitch_deg are always REP-103 FLU body angles (roll about x
    # forward, pitch about y left), whatever frame_nav says; only yaw_deg and
    # the x/y/z position change between ENU and NED.
    'roll_deg': 0.0,
    'pitch_deg': 0.0,
    'yaw_deg': 0.0,
    # Angular rates in Degrees per second in specified 3d frame
    'roll_deg_per_sec': 0.0,
    'pitch_deg_per_sec': 0.0,
    'yaw_deg_per_sec': 0.0,

    'has_altitude': False,
    'time_altitude': 0.0,
    # Altitude should be provided in postivie meters in specified alt frame
    'altitude_m': 0.0,
    # Vertical rate (altitude change), meters per second
    'altitude_m_per_sec': 0.0,

    'has_depth': False,
    'time_depth': 0.0,
    # Depth should be provided in positive meters
    'depth_m': 0.0,
    # Depth rate (depth change), meters per second
    'depth_m_per_sec': 0.0,

    ###########################
    'has_pan_tilt': False,
    'time_pan_tilt': 0.0,
    'pt_transform': copy.deepcopy(BLANK_TRANSFORM_DICT),
    # Pan Tilt should be provided in positive degs
    'pan_deg': 0.0,
    'tilt_deg': 0.0,
    'pan_deg_per_sec': 0.0,
    'tilt_deg_per_sec': 0.0,

    'pan_tilt_latitude': 0.0,
    'pan_tilt_longitude': 0.0,
    'pan_tilt_location_m_per_sec': 0.0,

    'pan_tilt_heading_deg': 0.0,
    'pan_tilt_heading_deg_per_sec': 0.0,
    'pan_tilt_heading_m_per_sec': 0.0,

    'pan_tilt_x_m': 0.0,
    'pan_tilt_y_m': 0.0,
    'pan_tilt_z_m': 0.0,
    'pan_tilt_x_m_per_sec': 0.0,
    'pan_tilt_y_m_per_sec': 0.0,
    'pan_tilt_z_m_per_sec': 0.0,

    'pan_tilt_roll_deg': 0.0,
    'pan_tilt_pitch_deg': 0.0,
    'pan_tilt_yaw_deg': 0.0,
    'pan_tilt_roll_deg_per_sec': 0.0,
    'pan_tilt_pitch_deg_per_sec': 0.0,
    'pan_tilt_yaw_deg_per_sec': 0.0,

    'pan_tilt_altitude_m': 0.0,
    'pan_tilt_altitude_m_per_sec': 0.0,

    'pan_tilt_depth_m': 0.0,
    'pan_tilt_depth_m_per_sec': 0.0,
    
}


BLANK_NAVPOSE= {
    'timestamp': 0,
    'navpose_frame': 'None',
    'navpose_description': 'None',
    'frame_nav': 'ENU',
    'frame_altitude': 'WGS84',
    'frame_depth': 'MSL',

    'geoid_height_meters': 0.0,

    'latitude': 0.0,
    'longitude': 0.0,
    # Speed over ground, meters per second
    'location_m_per_sec': 0.0,

    'heading_deg': 0.0,
    # Ground speed in the heading direction, meters per second
    'heading_deg_per_sec': 0.0,
    'heading_m_per_sec': 0.0,

    'x_m': 0.0,
    'y_m': 0.0,
    'z_m': 0.0,
    # Linear velocity in Meters per second in specified 3d frame
    'x_m_per_sec': 0.0,
    'y_m_per_sec': 0.0,
    'z_m_per_sec': 0.0,


    'roll_deg': 0.0,
    'pitch_deg': 0.0,
    'yaw_deg': 0.0,
    # Angular rates in Degrees per second in specified 3d frame
    'roll_deg_per_sec': 0.0,
    'pitch_deg_per_sec': 0.0,
    'yaw_deg_per_sec': 0.0,

    'altitude_m': 0.0,
    # Vertical rate (altitude change), meters per second
    'altitude_m_per_sec': 0.0,

    'depth_m': 0.0,
    # Depth rate (depth change), meters per second
    'depth_m_per_sec': 0.0,

    'pan_deg': 0.0,
    'tilt_deg': 0.0,
    'pan_deg_per_sec': 0.0,
    'tilt_deg_per_sec': 0.0,

}

BLANK_NAVPOSE_TRACK_DICT = {
    # altitude in 'WGS84' frame
    # depth in 'DEPTH' frame
    'timestamp': 0.0,
    # Location Lat,Long
    'latitude': 0.0,
    'longitude': 0.0,
    'heading_deg': 0.0,
    'roll_deg': 0.0,
    'pitch_deg': 0.0,
    'yaw_deg': 0.0,
    'altitude_m': 0.0,
    'depth_m': 0.0,
    'has_pan_tilt': False,
    'time_pan_tilt': 0.0,
    'pan_deg': 0.0,
    'tilt_deg': 0.0
}




BLANK_TRANSFORM_LIST = [0,0,0,0,0,0,0]


#######################
# NavPose Dict and Msg Helper Functions
###########################################

def clear_navpose_dict_comp(comp_name,npdata_dict):
    success = False
    try:
      if comp_name == 'location':
          npdata_dict['has_location'] = False
          npdata_dict['time_location'] = 0.0
          npdata_dict['latitude'] = 0.0
          npdata_dict['longitude'] = 0.0
          npdata_dict['location_m_per_sec'] = 0.0
      if  comp_name == 'heading':
          npdata_dict['has_heading'] = False
          npdata_dict['time_heading'] = 0.0
          npdata_dict['heading_deg'] = 0.0
          npdata_dict['heading_deg_per_sec'] = 0.0
          npdata_dict['heading_m_per_sec'] = 0.0
      if  comp_name == 'orientation':
          npdata_dict['has_orientation'] = False
          npdata_dict['time_orientation']  = 0.0
          npdata_dict['roll_deg']  = 0.0
          npdata_dict['pitch_deg']  = 0.0
          npdata_dict['yaw_deg']  = 0.0
          npdata_dict['roll_deg_per_sec']  = 0.0
          npdata_dict['pitch_deg_per_sec']  = 0.0
          npdata_dict['yaw_deg_per_sec']  = 0.0
      if  comp_name == 'position':
          npdata_dict['has_position'] = False
          npdata_dict['time_position'] = 0.0
          npdata_dict['x_m']  = 0.0
          npdata_dict['y_m']  = 0.0
          npdata_dict['z_m']  = 0.0
          npdata_dict['x_m_per_sec']  = 0.0
          npdata_dict['y_m_per_sec']  = 0.0
          npdata_dict['z_m_per_sec']  = 0.0
          npdata_dict['has_velocity'] = False
          npdata_dict['time_velocity'] = 0.0
      if  comp_name == 'altitude':
          npdata_dict['has_altitude'] = False
          npdata_dict['time_altitude']  = 0.0
          npdata_dict['altitude_m']  = 0.0
          npdata_dict['altitude_m_per_sec']  = 0.0
      if  comp_name == 'depth':
          npdata_dict['has_depth'] = False
          npdata_dict['time_depth']  = 0.0
          npdata_dict['depth_m']  = 0.0
          npdata_dict['depth_m_per_sec']  = 0.0
          
      if  comp_name == 'pan_tilt':
          npdata_dict['has_pan_tilt'] = False
          npdata_dict['time_pan_tilt']  = 0.0
          npdata_dict['pan_deg']  = 0.0
          npdata_dict['tilt_deg']  = 0.0
          npdata_dict['pan_deg_per_sec']  = 0.0
          npdata_dict['tilt_deg_per_sec']  = 0.0

          npdata_dict['pan_tilt_latitude']  = 0.0
          npdata_dict['pan_tilt_longitude']  = 0.0
          npdata_dict['pan_tilt_location_m_per_sec']  = 0.0

          npdata_dict['pan_tilt_heading_deg']  = 0.0
          npdata_dict['pan_tilt_heading_deg_per_sec']  = 0.0
          npdata_dict['pan_tilt_heading_m_per_sec']  = 0.0

          npdata_dict['pan_tilt_x_m']  = 0.0
          npdata_dict['pan_tilt_y_m']  = 0.0
          npdata_dict['pan_tilt_z_m']  = 0.0
          npdata_dict['pan_tilt_x_m_per_sec']  = 0.0
          npdata_dict['pan_tilt_y_m_per_sec']  = 0.0
          npdata_dict['pan_tilt_z_m_per_sec']  = 0.0

          npdata_dict['pan_tilt_roll_deg']  = 0.0
          npdata_dict['pan_tilt_pitch_deg']  = 0.0
          npdata_dict['pan_tilt_yaw_deg']  = 0.0
          npdata_dict['pan_tilt_roll_deg_per_sec']  = 0.0
          npdata_dict['pan_tilt_pitch_deg_per_sec']  = 0.0
          npdata_dict['pan_tilt_yaw_deg_per_sec']  = 0.0

          npdata_dict['pan_tilt_altitude_m']  = 0.0
          npdata_dict['pan_tilt_altitude_m_per_sec']  = 0.0

          npdata_dict['pan_tilt_depth_m']  = 0.0
          npdata_dict['pan_tilt_depth_m_per_sec']  = 0.0
    except:
      pass
    return npdata_dict


def update_navpose_dict_from_dict(npdata_dict_org,npdata_dict_new):
    success = False
    np_dict = copy.deepcopy(npdata_dict_org)
    if npdata_dict_org is not None and npdata_dict_new is not None:
      try:
        if npdata_dict_new['has_location'] == True:
            npdata_dict_org['has_location'] = True
            npdata_dict_org['time_location'] = npdata_dict_new['time_location']
            npdata_dict_org['latitude'] = npdata_dict_new['latitude']
            npdata_dict_org['longitude'] = npdata_dict_new['longitude']
            npdata_dict_org['location_m_per_sec'] = npdata_dict_new['location_m_per_sec']
        if npdata_dict_new['has_heading'] == True:
            npdata_dict_org['has_heading'] = True
            npdata_dict_org['time_heading'] = npdata_dict_new['time_heading']
            npdata_dict_org['heading_deg'] = npdata_dict_new['heading_deg']
            npdata_dict_org['heading_deg_per_sec'] = npdata_dict_new['heading_deg_per_sec']
            npdata_dict_org['heading_m_per_sec'] = npdata_dict_new['heading_m_per_sec']
        if npdata_dict_new['has_orientation'] == True:
            npdata_dict_org['has_orientation'] = True
            npdata_dict_org['time_orientation'] = npdata_dict_new['time_orientation']
            npdata_dict_org['roll_deg'] = npdata_dict_new['roll_deg']
            npdata_dict_org['pitch_deg'] = npdata_dict_new['pitch_deg']
            npdata_dict_org['yaw_deg'] = npdata_dict_new['yaw_deg']
            npdata_dict_org['roll_deg_per_sec'] = npdata_dict_new['roll_deg_per_sec']
            npdata_dict_org['pitch_deg_per_sec'] = npdata_dict_new['pitch_deg_per_sec']
            npdata_dict_org['yaw_deg_per_sec'] = npdata_dict_new['yaw_deg_per_sec']
        if npdata_dict_new['has_position'] == True:
            npdata_dict_org['has_position'] = True
            npdata_dict_org['time_position'] = npdata_dict_new['time_position']
            npdata_dict_org['x_m'] = npdata_dict_new['x_m']
            npdata_dict_org['y_m'] = npdata_dict_new['y_m']
            npdata_dict_org['z_m'] = npdata_dict_new['z_m']
        # .get, not [] -- navpose_mgr's fixed navposes are reloaded from saved
        # config written before this key existed, and a KeyError here is
        # swallowed by the bare except below, silently dropping the whole merge.
        if npdata_dict_new.get('has_velocity', False) == True:
            npdata_dict_org['has_velocity'] = True
            npdata_dict_org['time_velocity'] = npdata_dict_new.get('time_velocity', 0.0)
            npdata_dict_org['x_m_per_sec'] = npdata_dict_new['x_m_per_sec']
            npdata_dict_org['y_m_per_sec'] = npdata_dict_new['y_m_per_sec']
            npdata_dict_org['z_m_per_sec'] = npdata_dict_new['z_m_per_sec']
        if npdata_dict_new['has_altitude'] == True:
            npdata_dict_org['has_altitude'] = True
            npdata_dict_org['time_altitude'] = npdata_dict_new['time_altitude']
            npdata_dict_org['altitude_m'] = npdata_dict_new['altitude_m']
            npdata_dict_org['altitude_m_per_sec'] = npdata_dict_new['altitude_m_per_sec']
        if npdata_dict_new['has_depth'] == True:
            npdata_dict_org['has_depth'] = True
            npdata_dict_org['time_depth'] = npdata_dict_new['time_depth']
            npdata_dict_org['depth_m'] = npdata_dict_new['depth_m']
            npdata_dict_org['depth_m_per_sec'] = npdata_dict_new['depth_m_per_sec']

        if npdata_dict_new['has_pan_tilt'] == True:
            npdata_dict_org['has_pan_tilt'] = True
            npdata_dict_org['time_pan_tilt'] = npdata_dict_new['time_pan_tilt']
            npdata_dict_org['pan_deg'] = npdata_dict_new['pan_deg']
            npdata_dict_org['tilt_deg'] = npdata_dict_new['tilt_deg']
            npdata_dict_org['pan_deg_per_sec'] = npdata_dict_new['pan_deg_per_sec']
            npdata_dict_org['tilt_deg_per_sec'] = npdata_dict_new['tilt_deg_per_sec']

            npdata_dict_org = transform_pt_navpose_dict(npdata_dict_org)
        np_dict = npdata_dict_org
      except:
        pass
    return np_dict



def update_navpose_resets_dict_from_updates(np_resets_dict, npdata_dict_org, npdata_update_new, npdata_update_last, comp_name, update_on_crossing = False, update_crossing = 0):
    success = False
    if npdata_dict_org is not None and npdata_update_new is not None  and npdata_update_last is not None:
      try:
        if npdata_update_new['has_location'] == True and comp_name == 'location':
            np_resets_dict['has_location'] = True
            if update_on_crossing == False:
              np_resets_dict['time_location'] = npdata_update_new['time_location']
              np_resets_dict['latitude'] = npdata_update_new['latitude']
              np_resets_dict['longitude'] = npdata_update_new['longitude']
            elif npdata_update_last['has_location'] == True:
              np_resets_dict['time_location'] = npdata_update_new['time_location']
              np_resets_dict['latitude'] = npdata_update_new['latitude'] if nepi_utils.value_is_between(update_crossing, npdata_update_new['latitude'], npdata_update_last['latitude']) else np_resets_dict['latitude']
              np_resets_dict['longitude'] = npdata_update_new['longitude'] if nepi_utils.value_is_between(update_crossing, npdata_update_new['longitude'], npdata_update_last['longitude']) else np_resets_dict['longitude']
            np_resets_dict['has_location'] = True
        
            
        if npdata_update_new['has_heading'] == True and comp_name == 'heading':
            np_resets_dict['has_heading'] = True
            if update_on_crossing == False:
              np_resets_dict['time_heading'] = npdata_update_new['time_heading']
              np_resets_dict['heading'] = clean_angle(npdata_update_new['heading'] - npdata_dict_org['heading'])
            elif npdata_update_last['has_heading'] == True:
              np_resets_dict['time_heading'] = npdata_update_new['time_heading']
              np_resets_dict['heading'] = clean_angle(npdata_update_new['heading'] - npdata_dict_org['heading']) if nepi_utils.value_is_between(update_crossing, npdata_update_new['heading'], npdata_update_last['heading']) else np_resets_dict['heading']

        if npdata_update_new['has_orientation'] == True and comp_name == 'orientation':
            np_resets_dict['has_orientation'] = True
            if update_on_crossing == False:
              np_resets_dict['time_orientation'] = npdata_update_new['time_orientation']
              np_resets_dict['roll_deg'] = clean_angle(npdata_update_new['roll_deg'] - npdata_dict_org['roll_deg'])
              np_resets_dict['pitch_deg'] = clean_angle(npdata_dict_org['pitch_deg'] - npdata_update_new['pitch_deg'])
              np_resets_dict['yaw_deg'] = clean_angle(npdata_update_new['yaw_deg'] - npdata_dict_org['yaw_deg'])
            elif npdata_update_last['has_orientation'] == True:
              np_resets_dict['time_orientation'] = npdata_update_new['time_orientation']
              np_resets_dict['roll_deg'] = clean_angle(-npdata_update_new['roll_deg'] - npdata_dict_org['roll_deg']) if nepi_utils.value_is_between(update_crossing, npdata_update_new['roll_deg'], npdata_update_last['roll_deg']) else np_resets_dict['roll_deg']
              np_resets_dict['pitch_deg'] = clean_angle(npdata_update_new['pitch_deg'] - npdata_dict_org['pitch_deg']) if nepi_utils.value_is_between(update_crossing, npdata_update_new['pitch_deg'], npdata_update_last['pitch_deg']) else np_resets_dict['pitch_deg']
              np_resets_dict['yaw_deg'] = clean_angle(npdata_update_new['yaw_deg'] - npdata_dict_org['yaw_deg']) if nepi_utils.value_is_between(update_crossing, npdata_update_new['yaw_deg'], npdata_update_last['yaw_deg']) else np_resets_dict['yaw_deg']

        if npdata_update_new['has_position'] == True and comp_name == 'position':
            np_resets_dict['has_position'] = True
            if update_on_crossing == False:
              np_resets_dict['time_position'] = npdata_update_new['time_position']
              np_resets_dict['x_m'] = npdata_update_new['x_m'] - npdata_dict_org['x_m']
              np_resets_dict['y_m'] = npdata_update_new['y_m'] - npdata_dict_org['y_m']
              np_resets_dict['z_m'] = npdata_update_new['z_m'] - npdata_dict_org['z_m']
            elif npdata_update_last['has_position'] == True:
              np_resets_dict['time_position'] = npdata_update_new['time_location']
              np_resets_dict['x_m'] = npdata_update_new['x_m'] - npdata_dict_org['x_m'] if nepi_utils.value_is_between(update_crossing, npdata_update_new['x_m'], npdata_update_last['x_m']) else np_resets_dict['x_m']
              np_resets_dict['y_m'] = npdata_update_new['y_m'] - npdata_dict_org['y_m'] if nepi_utils.value_is_between(update_crossing, npdata_update_new['y_m'], npdata_update_last['y_m']) else np_resets_dict['y_m']
              np_resets_dict['z_m'] = npdata_update_new['z_m'] - npdata_dict_org['z_m'] if nepi_utils.value_is_between(update_crossing, npdata_update_new['z_m'], npdata_update_last['z_m']) else np_resets_dict['z_m']

        if npdata_update_new['has_altitude'] == True and comp_name == 'altitude':
            np_resets_dict['has_altitude'] = True
            if update_on_crossing == False:
              np_resets_dict['time_altitude'] = npdata_update_new['time_altitude']
              np_resets_dict['altitude_m'] = npdata_update_new['altitude_m'] - npdata_dict_org['altitude_m']
            elif npdata_update_last['has_altitude'] == True:
              np_resets_dict['time_altitude'] = npdata_update_new['time_altitude']
              np_resets_dict['altitude_m'] = npdata_update_new['altitude_m'] - npdata_dict_org['altitude_m'] if nepi_utils.value_is_between(update_crossing, npdata_update_new['altitude_m'], npdata_update_last['altitude_m']) else np_resets_dict['altitude_m']

        if npdata_update_new['has_depth'] == True and comp_name == 'depth':
            np_resets_dict['has_depth'] = True
            if update_on_crossing == False:
              np_resets_dict['time_detph'] = npdata_update_new['time_depth']
              np_resets_dict['depth_m'] = npdata_update_new['depth_m'] - npdata_dict_org['depth_m']
            elif npdata_update_last['has_depth'] == True:
              np_resets_dict['time_detph'] = npdata_update_new['time_detph']
              np_resets_dict['depth_m'] = npdata_update_new['depth_m'] - npdata_dict_org['depth_m'] if nepi_utils.value_is_between(update_crossing, npdata_update_new['depth_m'], npdata_update_last['depth_m']) else np_resets_dict['depth_m']

        if npdata_update_new['has_pan_tilt'] == True and comp_name == 'pan_tilt':
            np_resets_dict['has_pan_tilt'] = True
            if update_on_crossing == False:
              np_resets_dict['time_pan_tilt'] = npdata_update_new['time_pan_tilt']
              np_resets_dict['pan_deg'] = clean_angle(npdata_update_new['pan_deg'] - npdata_dict_org['pan_deg'])
              np_resets_dict['tilt_deg'] = clean_angle(npdata_update_new['tilt_deg'] - npdata_dict_org['tilt_deg'])
            elif npdata_update_last['has_pan_tilt'] == True:
              np_resets_dict['time_pan_tilt'] = npdata_update_new['time_pan_tilt']
              np_resets_dict['pan_deg'] = clean_angle(npdata_update_new['pan_deg'] - npdata_dict_org['pan_deg']) if nepi_utils.value_is_between(update_crossing, npdata_update_new['pan_deg'], npdata_update_last['pan_deg']) else np_resets_dict['pan_deg']
              np_resets_dict['tilt_deg'] = clean_angle(npdata_update_new['tilt_deg'] - npdata_dict_org['tilt_deg']) if nepi_utils.value_is_between(update_crossing, npdata_update_new['tilt_deg'], npdata_update_last['tilt_deg']) else np_resets_dict['tilt_deg']
      except Exception as e:
        print("NavPose Dict resets update failed: " + str(e))
    return np_resets_dict


def update_navpose_dict_from_offsets(npdata_dict_org, np_offsets_dict):
    success = False
    
    if npdata_dict_org is not None and np_offsets_dict is not None:
      try:
        if np_offsets_dict['has_location'] == True:
              npdata_dict_org['time_location'] = np_offsets_dict['time_location']
              npdata_dict_org['latitude'] = np_offsets_dict['latitude']
              npdata_dict_org['longitude'] = np_offsets_dict['longitude']
           
            
        if np_offsets_dict['has_heading'] == True:
              npdata_dict_org['time_heading'] = np_offsets_dict['time_heading']
              npdata_dict_org['heading'] = clean_angle(npdata_dict_org['heading'] + np_offsets_dict['heading'])
      

        if np_offsets_dict['has_orientation'] == True:
              npdata_dict_org['time_orientation'] = np_offsets_dict['time_orientation']
              npdata_dict_org['roll_deg'] = clean_angle(npdata_dict_org['roll_deg'] + np_offsets_dict['roll_deg'])
              npdata_dict_org['pitch_deg'] = clean_angle(npdata_dict_org['pitch_deg'] + np_offsets_dict['pitch_deg'])
              npdata_dict_org['yaw_deg'] = clean_angle(npdata_dict_org['yaw_deg'] + np_offsets_dict['yaw_deg'])

        if np_offsets_dict['has_position'] == True:
              npdata_dict_org['time_position'] = np_offsets_dict['time_position']
              npdata_dict_org['x_m'] = npdata_dict_org['_'] + np_offsets_dict['x_m']
              npdata_dict_org['y_m'] = npdata_dict_org['y_m'] + np_offsets_dict['y_m']
              npdata_dict_org['z_m'] = npdata_dict_org['z_m'] + np_offsets_dict['z_m']


        if np_offsets_dict['has_altitude'] == True:
              npdata_dict_org['time_altitude'] = np_offsets_dict['time_altitude']
              npdata_dict_org['altitude_m'] = npdata_dict_org['altitude_m'] + np_offsets_dict['altitude_m']
        
        if np_offsets_dict['has_depth'] == True:
              npdata_dict_org['time_detph'] = np_offsets_dict['time_depth']
              npdata_dict_org['depth_m'] = npdata_dict_org['depth_m'] + np_offsets_dict['depth_m']
         

        if np_offsets_dict['has_pan_tilt'] == True:
              npdata_dict_org['time_pan_tilt'] = np_offsets_dict['time_pan_tilt']
              npdata_dict_org['pan_deg'] = clean_angle(npdata_dict_org['pan_deg'] + np_offsets_dict['pan_deg'])
              npdata_dict_org['tilt_deg'] = clean_angle(npdata_dict_org['tilt_deg'] + np_offsets_dict['tilt_deg'])
      except Exception as e:
        logger.log_warn("NavPose Dict update from offsets failed: " + str(e))
    return npdata_dict_org


def update_navpose_dict_from_msg(name, navpose_dict, msg, transform_dict = None):
    msg_type = msg._type
    update_dict = copy.deepcopy(BLANK_NAVPOSE_DICT)
    if name == 'location':
      if msg_type == 'nepi_interfaces/NavPoseLocation':
        try:
          update_dict['has_location'] = True
          update_dict['time_location'] = msg.timestamp if msg.timestamp != 0.0 else nepi_utils.get_time()
          update_dict['latitude'] = msg.latitude
          update_dict['longitude'] = msg.longitude
          update_dict['location_m_per_sec'] = msg.location_m_per_sec
        except:
          pass
      elif msg_type == 'sensor_msgs/NavSatFix':
        try:
          update_dict['has_location'] = True
          update_dict['time_location'] = nepi_sdk.sec_from_msg_stamp(msg.header.stamp)
          update_dict['latitude'] = msg.latitude
          update_dict['longitude'] = msg.longitude
        except:
          pass
      elif msg_type == 'geographic_msgs/GeoPoint':
        try:
          update_dict['has_location'] = True
          update_dict['time_location'] = nepi_utils.get_time()
          update_dict['latitude'] = msg.latitude
          update_dict['longitude'] = msg.longitude
        except:
          pass

    if name == 'heading':
      if msg_type == 'nepi_interfaces/NavPoseHeading':
        try:
          update_dict['has_heading'] = True
          update_dict['time_heading'] = msg.timestamp if msg.timestamp != 0.0 else nepi_utils.get_time()
          update_dict['heading_deg'] = msg.heading_deg
          update_dict['heading_deg_per_sec'] = msg.heading_deg_per_sec
          update_dict['heading_m_per_sec'] = msg.heading_m_per_sec
        except:
          pass
      if msg_type == 'nepi_interfaces/NavPoseOrientation':
        try:
          update_dict['has_heading'] = True
          update_dict['time_heading'] = msg.timestamp if msg.timestamp != 0.0 else nepi_utils.get_time()
          update_dict['heading_deg'] = msg.yaw_deg
          update_dict['heading_deg_per_sec'] = msg.yaw_deg_per_sec
        except:
          pass
      elif msg_type == 'nav_msgs/Odometry':
        try:
          data = msg.pose.pose.orientation
          quat = [data.x,data.y,data.z,data.w]
          [roll,pitch,yaw] = convert_quat2rpy(quat)
          update_dict['has_heading'] = True
          update_dict['time_heading'] = nepi_sdk.sec_from_msg_stamp(msg.header.stamp)
          update_dict['heading_deg'] = yaw
        except:
          pass
      elif msg_type == 'geometry_msgs/Pose':
        try:
          data = msg.orientation
          quat = [data.x,data.y,data.z,data.w]
          [roll,pitch,yaw] = convert_quat2rpy(quat)
          update_dict['has_heading'] = True
          update_dict['time_heading'] = nepi_utils.get_time()
          update_dict['heading_deg'] = yaw
        except:
          pass
      elif msg_type == 'geometry_msgs/Quaternion':
        try:
          data = msg
          quat = [data.x,data.y,data.z,data.w]
          [roll,pitch,yaw] = convert_quat2rpy(quat)
          update_dict['has_orientation'] = True
          update_dict['time_orientation'] = nepi_utils.get_time()
          update_dict['heading_deg'] = yaw
        except:
          pass
     
          
    if name == 'orientation':
      if msg_type == 'nepi_interfaces/NavPoseOrientation':
        try:
          update_dict['has_orientation'] = True
          update_dict['time_orientation'] = msg.timestamp if msg.timestamp != 0.0 else nepi_utils.get_time()
          update_dict['roll_deg'] = msg.roll_deg
          update_dict['pitch_deg'] = msg.pitch_deg
          update_dict['yaw_deg'] = msg.yaw_deg
          update_dict['roll_deg_per_sec'] = msg.roll_deg_per_sec
          update_dict['pitch_deg_per_sec'] = msg.pitch_deg_per_sec
          update_dict['yaw_deg_per_sec'] = msg.yaw_deg_per_sec
        except:
          pass
      elif msg_type == 'nav_msgs/Odometry':
        try:
          data = msg.pose.pose.orientation
          quat = [data.x,data.y,data.z,data.w]
          [roll,pitch,yaw] = convert_quat2rpy(quat)
          update_dict['has_orientation'] = True
          update_dict['time_orientation'] = nepi_sdk.sec_from_msg_stamp(msg.header.stamp)
          update_dict['roll_deg'] = roll
          update_dict['pitch_deg'] = pitch
          update_dict['yaw_deg'] = yaw
        except:
          pass
      elif msg_type == 'geometry_msgs/Pose':
        try:
          data = msg.orientation
          quat = [data.x,data.y,data.z,data.w]
          [roll,pitch,yaw] = convert_quat2rpy(quat)
          update_dict['has_orientation'] = True
          update_dict['time_orientation'] = nepi_utils.get_time()
          update_dict['roll_deg'] = roll
          update_dict['pitch_deg'] = pitch
          update_dict['yaw_deg'] = yaw
        except:
          pass
      elif msg_type == 'geometry_msgs/Quaternion':
        try:
          data = msg
          quat = [data.x,data.y,data.z,data.w]
          [roll,pitch,yaw] = convert_quat2rpy(quat)
          update_dict['has_orientation'] = True
          update_dict['time_orientation'] = nepi_utils.get_time()
          update_dict['roll_deg'] = roll
          update_dict['pitch_deg'] = pitch
          update_dict['yaw_deg'] = yaw
        except:
          pass

    if name == 'position':
      if msg_type == 'nepi_interfaces/NavPosePosition':
        try:
          update_dict['has_position'] = True
          update_dict['time_position'] = msg.timestamp if msg.timestamp != 0.0 else nepi_utils.get_time()
          update_dict['x_m'] = msg.x_m
          update_dict['y_m'] = msg.y_m
          update_dict['z_m'] = msg.y_m
          update_dict['x_m_per_sec'] = msg.x_m_per_sec
          update_dict['y_m_per_sec'] = msg.y_m_per_sec
          update_dict['z_m_per_sec'] = msg.z_m_per_sec
          # The component msg carries no velocity flag. Its publisher writes
          # -999 when it has none (data_if.py position_pub), so that is the
          # flag -- otherwise a position-only source's 0.0 would come back
          # through navpose_mgr as a real reading.
          update_dict['has_velocity'] = (msg.x_m_per_sec != -999)
          update_dict['time_velocity'] = update_dict['time_position']
        except:
          pass
      elif msg_type == 'nav_msgs/Odometry':
        try:
          data = msg.pose.pose.position
          pos = [data.x,data.y,data.z]
          update_dict['has_position'] = True
          update_dict['time_position'] = nepi_sdk.sec_from_msg_stamp(msg.header.stamp)
          update_dict['x_m'] = pos[0]
          update_dict['y_m'] = pos[1]
          update_dict['z_m'] = pos[2]
        except:
          pass
      elif msg_type == 'geometry_msgs/Pose':
        try:
          data = msg.position
          pos = [data.x,data.y,data.z]
          update_dict['has_position'] = True
          update_dict['time_position'] = nepi_utils.get_time()
          update_dict['x_m'] = pos[0]
          update_dict['y_m'] = pos[1]
          update_dict['z_m'] = pos[2]
        except:
          pass
      elif msg_type == 'geometry_msgs/Point':
        try:
          data = msg
          pos = [data.x,data.y,data.z]
          update_dict['has_position'] = True
          update_dict['time_position'] = nepi_utils.get_time()
          update_dict['x_m'] = pos[0]
          update_dict['y_m'] = pos[1]
          update_dict['z_m'] = pos[2]
        except:
          pass

   
    if name == 'altitude':
      if msg_type == 'nepi_interfaces/NavPosePosition':
        try:
          update_dict['has_altitude'] = True
          update_dict['time_altitude'] = msg.timestamp
          update_dict['altitude_m'] = msg.y_m
        except:
          pass
      elif msg_type == 'nepi_interfaces/NavPoseAltitude':
        try:
          update_dict['has_altitude'] = True
          update_dict['time_altitude'] = msg.timestamp
          update_dict['altitude_m'] = msg.altitude_m
          update_dict['altitude_m_per_sec'] = msg.altitude_m_per_sec
        except:
          pass
      elif msg_type == 'sensor_msgs/NavSatFix':
        try:
          update_dict['has_altitude'] = True
          update_dict['time_altitude'] = nepi_sdk.sec_from_msg_stamp(msg.header.stamp)
          update_dict['altitude_m'] = msg.altitude
        except:
          pass
      elif msg_type == 'geographic_msgs/GeoPoint':
        try:
          update_dict['has_altitude'] = True
          update_dict['time_altitude'] = nepi_utils.get_time()
          update_dict['altitude_m'] = msg.altitude
        except:
          pass

    if name == 'depth':
      if msg_type == 'nepi_interfaces/NavPoseDepth':
        try:
          update_dict['has_depth'] = True
          update_dict['time_depth'] = msg.timestamp if msg.timestamp != 0.0 else nepi_utils.get_time()
          update_dict['depth_m'] = msg.depth_m
          update_dict['depth_m_per_sec'] = msg.depth_m_per_sec
        except:
          pass
      elif msg_type == 'nepi_interfaces/NavPoseAltitude':
        try:
          update_dict['has_depth'] = True
          update_dict['time_depth'] = msg.timestamp
          update_dict['depth_m'] = 0 - msg.altitude_m
          update_dict['depth_m_per_sec'] = 0 - msg.altitude_m_per_sec
        except:
          pass
      elif msg_type == 'sensor_msgs/NavSatFix':
        try:
          update_dict['has_depth'] = True
          update_dict['time_depth'] = nepi_sdk.sec_from_msg_stamp(msg.header.stamp)
          update_dict['depth_m'] = 0 - msg.altitude
        except:
          pass
      elif msg_type == 'geographic_msgs/GeoPoint':
        try:
          update_dict['has_depth'] = True
          update_dict['time_depth'] = nepi_utils.get_time()
          update_dict['depth_m'] = 0 - msg.altitude
        except:
          pass

    if name == 'pan_tilt':
      if msg_type == 'nepi_interfaces/NavPosePanTilt':
        try:
          update_dict['has_pan_tilt'] = True
          update_dict['time_pan_tilt'] = msg.timestamp
          update_dict['pan_deg'] = msg.pan_deg
          update_dict['tilt_deg'] = msg.tilt_deg
          update_dict['pan_deg_per_sec'] = msg.pan_deg_per_sec
          update_dict['tilt_deg_per_sec'] = msg.tilt_deg_per_sec
        except:
          pass


    #logger.log_warn("Transforming NavPose Dict", data = [name,update_dict,transform_dict], throttle_s = 5.0)
    tnp_dict = transform_navpose_dict(update_dict,transform_dict)
    #logger.log_warn("Updating NavPose Dict", data = [name,update_dict,transform_dict], throttle_s = 5.0)
    navpose_dict = update_navpose_dict_from_dict(navpose_dict,tnp_dict)

      
    #logger.log_warn("Updated NavPose Dict", data = [name,update_dict], throttle_s = 5.0)


    return navpose_dict


#######################
# NavPose Transform Functions
###########################################

def check_transform_dict(transform_dict):
  blank_transform = copy.deepcopy(BLANK_TRANSFORM_DICT)
  for key in blank_transform.keys():
    if key not in transform_dict.keys():
      transform_dict[key] = blank_transform[key]
  return transform_dict


def update_transform_dict_from_list(transform_dict, transform_list = None, offset_list = None):
  # transform_list = [x_m, y_m, z_m, roll_deg, pitch_deg, yaw_deg, heading_deg]
  # Descriptions are left blank so an all-zero list stays == BLANK_TRANSFORM_DICT (identity no-op)
  if transform_list is not None:
    try:
      transform_dict['x_m'] = round(float(transform_list[0]),3)
      transform_dict['y_m'] = round(float(transform_list[1]),3)
      transform_dict['z_m'] = round(float(transform_list[2]),3)

      transform_dict['roll_deg'] = round(float(transform_list[3]),3)
      transform_dict['pitch_deg'] = round(float(transform_list[4]),3)
      transform_dict['yaw_deg'] = round(float(transform_list[5]),3)

      transform_dict['heading_deg'] = round(float(transform_list[6]),3)
    except Exception as e:
      logger.log_warn("Failed to update Transform Data dict from list: " + str(e), throttle_s = 5.0)


  if offset_list is not None:
    try:
      transform_dict['x_m_offset'] = round(float(offset_list[0]),3)
      transform_dict['y_m_offset'] = round(float(offset_list[1]),3)
      transform_dict['z_m_offset'] = round(float(offset_list[2]),3)

      transform_dict['roll_deg_offset'] = round(float(offset_list[3]),3)
      transform_dict['pitch_deg_offset'] = round(float(offset_list[4]),3)
      transform_dict['yaw_deg_offset'] = round(float(offset_list[5]),3)

      transform_dict['heading_deg_offset'] = round(float(offset_list[6]),3)
    except Exception as e:
      logger.log_warn("Failed to update Transform Data dict from list: " + str(e), throttle_s = 5.0)
  return transform_dict


def clear_transforms(transform_dict):
    try:
      transform_dict['x_m'] = 0
      transform_dict['y_m'] = 0
      transform_dict['z_m'] = 0

      transform_dict['roll_deg'] = 0
      transform_dict['pitch_deg'] = 0
      transform_dict['yaw_deg'] = 0
      transform_dict['heading_deg'] = 0
    except Exception as e:
      transform_dict = copy.deepcopy(BLANK_TRANSFORM_DICT)
    return transform_dict


def clear_offsets(transform_dict):
    try:
      transform_dict['x_m_offset'] = 0
      transform_dict['y_m_offset'] = 0
      transform_dict['z_m_offset'] = 0

      transform_dict['roll_deg_offset'] = 0
      transform_dict['pitch_deg_offset'] = 0
      transform_dict['yaw_deg_offset'] = 0
      transform_dict['heading_deg_offset'] = 0
    except Exception as e:
      transform_dict = copy.deepcopy(BLANK_TRANSFORM_DICT)
    return transform_dict






def transform_object_pose(current_pose, rpy_rotation, units='deg'):
    """
    Transforms an object's XYZRPY pose given a RPY rotation in base frame.
    
    Args:
        current_pose: List or array [x, y, z, r, p, y]
        rpy_rotation: Rotation to apply [r, p, y] (base frame)
        units: 'deg' or 'rad'
        
    Returns:
        Updated [x, y, z, r, p, y]
    """
    # 1. Decompose input
    x, y, z, r, p, y = current_pose
    dr, dp, dy = rpy_rotation
    
    # 2. Create rotation objects
    # Current orientation
    r_obj = R.from_euler('xyz', [r, p, y], degrees=(units=='deg'))
    # Rotation to apply in base frame
    r_base = R.from_euler('xyz', [dr, dp, dy], degrees=(units=='deg'))
    
    # 3. Combine rotations (Base frame rotation = Premultiplication)
    r_new = r_base * r_obj
    new_rpy = r_new.as_euler('xyz', degrees=(units=='deg'))
    
    # 4. Position remains same if rotation is about own origin in base frame
    # If rotation is about base frame origin, position must be rotated:
    new_pos = r_base.apply([x, y, z])
    
    return [new_pos[0], new_pos[1], new_pos[2], 
            new_rpy[0], new_rpy[1], new_rpy[2]]


def transform_navpose_dict(navpose_dict, transform_dict, is_pan_tilt = False):
  # logger.log_warn("Transforming NavPose Dict", data = [navpose_dict,transform_dict], throttle_s = 5.0)
  #logger.log_warn("passing transform_dict: " + str(navpose_dict), throttle_s = 5.0)
  success = True
  tnp_dict = copy.deepcopy(BLANK_NAVPOSE_DICT)
  if navpose_dict is None:
    navpose_dict = dict()

  for key in tnp_dict.keys():
    if key in navpose_dict.keys():
      try:
        if int(float(navpose_dict[key])) == -999:
          navpose_dict[key] = 0
      except:
        pass
    else: 
      navpose_dict[key] = tnp_dict[key]
    tnp_dict[key] = navpose_dict[key]

  #logger.log_warn("Transforming NavPose", data = tnp_dict , throttle_s = 10)
  if transform_dict is not None:
      tx = transform_dict['x_m'] + transform_dict.get('x_m_offset',0)
      ty = transform_dict['y_m'] + transform_dict.get('y_m_offset',0)
      tz = transform_dict['z_m'] + transform_dict.get('z_m_offset',0)
      tr = transform_dict['roll_deg'] + transform_dict.get('roll_deg_offset',0)
      tp = transform_dict['pitch_deg'] + transform_dict.get('pitch_deg_offset',0)
      tyw = transform_dict['yaw_deg'] + transform_dict.get('yaw_deg_offset',0)
      th = transform_dict['heading_deg'] + transform_dict.get('heading_deg_offset',0)
     

      ix = -1 if transform_dict['x_invert'] else 1
      iy = -1 if  transform_dict['y_invert'] else 1
      iz = -1 if  transform_dict['z_invert'] else 1
      ir = -1 if  transform_dict['roll_invert'] else 1
      ip = -1 if  transform_dict['pitch_invert'] else 1
      iyw = -1 if  transform_dict['yaw_invert'] else 1
      ih = -1 if  transform_dict['heading_invert'] else 1


      ##########################
      roll_deg = ir * navpose_dict['roll_deg']
      pitch_deg = ip * navpose_dict['pitch_deg']
      yaw_deg = iyw * navpose_dict['yaw_deg']
      [ar,ap,ayw]  = rotate_enu_angles([roll_deg, -1 * pitch_deg, 0],-1 * tyw,'z')
      #logger.log_warn("Got z rotate ar,ap,ayw", data = [ar,ap,ayw], throttle_s = 5.0)

      ##########################
      roll_deg_per_sec = ir *  navpose_dict['roll_deg_per_sec']
      pitch_deg_per_sec = ip *  navpose_dict['pitch_deg_per_sec']
      yaw_deg_per_sec = iyw * navpose_dict['yaw_deg_per_sec']


      [arr,apr,aywr]  = rotate_enu_angles([roll_deg_per_sec, -1 * pitch_deg_per_sec, 0 ],-1 * tyw,'z')
      #logger.log_warn("Got z dps rotate arr,apr,aywr", data = [arr,apr,aywr], throttle_s = 5.0)



      try:

        if navpose_dict['has_location'] == True:
          tnp_dict['has_location'] = True
          tnp_dict['time_location'] = navpose_dict['time_location']
          cur_geo = GeoPoint()
          cur_geo.latitude = navpose_dict['latitude']
          cur_geo.longitude = navpose_dict['longitude']
          tr_geo = get_geopoint_at_enu_point(cur_geo,[tx,ty,tz])
          tnp_dict['latitude'] = tr_geo.latitude
          tnp_dict['longitude'] = tr_geo.longitude
          tnp_dict['location_m_per_sec'] = navpose_dict['location_m_per_sec']



        if navpose_dict['has_orientation'] == True or is_pan_tilt == True: #or transform_dict['roll_deg'] != 0 or transform_dict['pitch_deg'] != 0 or transform_dict['yaw_deg'] != 0:
          tnp_dict['has_orientation'] = True
          tnp_dict['time_orientation'] = navpose_dict['time_orientation']


          tnp_dict['roll_deg'] = clean_angle(ar + tr)
          tnp_dict['pitch_deg'] = clean_angle(-1 * ap + tp)
          tnp_dict['yaw_deg'] = clean_angle(yaw_deg + tyw)

          tnp_dict['roll_deg_per_sec'] = clean_angle( arr)
          tnp_dict['pitch_deg_per_sec'] = clean_angle(-1 * apr)
          tnp_dict['yaw_deg_per_sec'] = clean_angle(yaw_deg_per_sec)


        if navpose_dict['has_position'] == True or is_pan_tilt == True: #or transform_dict['x_m'] != 0 or transform_dict['y_m'] != 0 or transform_dict['z_m'] != 0:
          tnp_dict['has_position'] = True
          tnp_dict['time_position'] = navpose_dict['time_position']

          npx = ix * navpose_dict['x_m'] + tx
          npy = iy * navpose_dict['y_m'] + ty
          npz = iz * navpose_dict['z_m'] + tz
          [npx,npy,npz]  = rotate_enu_point([npx,npy,npz],ar,'x')
          [npx,npy,npz]  = rotate_enu_point([npx,npy,npz],ap,'y')
          [npx,npy,npz]  = rotate_enu_point([npx,npy,npz],ayw,'z')
          [ tnp_dict['x_m'], tnp_dict['y_m'], tnp_dict['z_m'] ]=  [npx,npy,npz]

          
          npx = ix * navpose_dict['x_m_per_sec']
          npy = iy *  navpose_dict['y_m_per_sec']
          npz = iz *  navpose_dict['z_m_per_sec']
          [npx,npy,npz]  = rotate_enu_point([npx,npy,npz],ar,'x')
          [npx,npy,npz]  = rotate_enu_point([npx,npy,npz],ap,'y')
          [npx,npy,npz]  = rotate_enu_point([npx,npy,npz],ayw,'z')
          [ tnp_dict['x_m_per_sec'], tnp_dict['y_m_per_sec'], tnp_dict['z_m_per_sec'] ]=  [npx,npy,npz]

    
        # if navpose_dict['has_heading'] == True:
        #   if is_pan_tilt == False: #or transform_dict['yaw_deg'] != 0:
        #     navpose_dict['has_heading'] = True
        #     navpose_dict['heading_deg'] = clean_angle(iyw * navpose_dict['heading_deg']  + ayw)
        #     navpose_dict['heading_deg_per_sec'] = iyw * navpose_dict['heading_deg_per_sec']
        #     navpose_dict['heading_m_per_sec'] = navpose_dict['heading_m_per_sec']

        if navpose_dict['has_heading'] == True:
          tnp_dict['has_heading'] = True
          tnp_dict['time_heading'] = navpose_dict['time_heading']
          if is_pan_tilt == False: #or transform_dict['heading_deg'] != 0:
            tnp_dict['heading_deg'] = clean_angle(iyw * navpose_dict['yaw_deg']  + tyw)
            tnp_dict['heading_deg_per_sec'] = iyw * navpose_dict['yaw_deg_per_sec']
            tnp_dict['heading_deg'] = clean_angle(ih * tnp_dict['heading_deg'] + th)
            tnp_dict['heading_deg_per_sec'] = ih * tnp_dict['heading_deg_per_sec']
            tnp_dict['heading_m_per_sec'] = tnp_dict['heading_m_per_sec']


        if navpose_dict['has_altitude'] == True:
          tnp_dict['has_altitude'] = True
          tnp_dict['time_altitude'] = navpose_dict['time_altitude']
          if is_pan_tilt == False:
            tnp_dict['altitude_m'] = iz * navpose_dict['altitude_m']+ ty
            tnp_dict['altitude_m_per_sec'] = iz * navpose_dict['altitude_m_per_sec']
          else:
            tnp_dict['altitude_m'] = navpose_dict['altitude_m'] + ty


        if navpose_dict['has_depth'] == True:
          tnp_dict['has_depth'] = True
          tnp_dict['time_depth'] = navpose_dict['time_depth']
          if is_pan_tilt == False:
            tnp_dict['depth_m'] = iz * navpose_dict['depth_m'] + ty
            tnp_dict['depth_m_per_sec'] = iz * navpose_dict['depth_m_per_sec']
          else:
            tnp_dict['depth_m'] = navpose_dict['depth_m'] - ty

        # if navpose_dict['has_pan_tilt'] == True:
        #   tnp_dict['has_pan_tilt'] = True
        #   tnp_dict['time_pan_tilt'] = navpose_dict['time_pan_tilt']
        #   tnp_dict['pan_deg'] = iyw * navpose_dict['pan_deg'] # + tyw
        #   tnp_dict['pan_deg_per_sec'] = iyw * navpose_dict['pan_deg_per_sec']
        #   tnp_dict['tilt_deg'] = ip * navpose_dict['tilt_deg'] # + tp
        #   tnp_dict['tilt_deg_per_sec'] = ip * navpose_dict['tilt_deg_per_sec']
        tnp_dict['transform'] = transform_dict   
      except Exception as e:
        tnp_dict = navpose_dict
        logger.log_warn("Failed to transfrom NavPose dict: " + str(e), throttle_s = 5.0)


              


  #logger.log_warn("Transformed NavPose", data = tnp_dict , throttle_s = 10)
  return tnp_dict



def transform_pt_navpose_dict(navpose_dict, transform_dict = None, pt_transform_dict = None):
  #logger.log_warn("Transforming PT NavPose", data = [navpose_dict] , throttle_s = 10)
  # logger.log_warn("Starting with yaw and pt yaw", data = [navpose_dict['yaw_deg'], navpose_dict['pan_tilt_yaw_deg']], throttle_s = 10)

  if transform_dict is not None:
    navpose_dict = transform_navpose_dict(navpose_dict, transform_dict, is_pan_tilt = True)
  base_navpose_dict = copy.deepcopy(navpose_dict)
  if navpose_dict['has_pan_tilt'] == True:
      if pt_transform_dict is None:
        pt_transform_dict = copy.deepcopy(BLANK_TRANSFORM_DICT)
      # transform_dict = base_navpose_dict.get('transform',copy.deepcopy(BLANK_TRANSFORM_DICT))
      # navpose_dict['transform'] = transform_dict
      try:
        #logger.log_warn("Transforming PT NavPose", data = [navpose_dict, pt_transform_dict], throttle_s = 10)
        invert = -1 if pt_transform_dict['yaw_invert'] else 1
        navpose_dict['pan_deg'] = base_navpose_dict['pan_deg'] * invert  #+ pt_transform_dict['yaw_deg']
        invert = -1 if pt_transform_dict['pitch_invert'] else 1
        navpose_dict['tilt_deg'] = base_navpose_dict['tilt_deg'] * invert  #+ pt_transform_dict['pitch_deg']

        invert = -1 if pt_transform_dict['yaw_invert'] else 1
        navpose_dict['pan_deg_per_sec'] = base_navpose_dict['pan_deg_per_sec'] * invert
        invert = -1 if pt_transform_dict['pitch_invert'] else 1
        navpose_dict['tilt_deg_per_sec'] = base_navpose_dict['tilt_deg_per_sec'] * invert

        pan_deg = base_navpose_dict['pan_deg']
        tilt_deg = base_navpose_dict['tilt_deg']

        pan_deg_per_sec = base_navpose_dict['pan_deg_per_sec']
        tilt_deg_per_sec = base_navpose_dict['tilt_deg_per_sec']

        #logger.log_warn("Transformed PT NavPose", data = base_navpose_dict , throttle_s = 10)
        ## Transpose Source Frame Nav to Pan Tilt Frame
        tx = pt_transform_dict['x_m'] + pt_transform_dict.get('x_m_offset',0)
        ty = pt_transform_dict['y_m'] + pt_transform_dict.get('y_m_offset',0)
        tz = pt_transform_dict['z_m'] + pt_transform_dict.get('z_m_offset',0)
        tr = pt_transform_dict['roll_deg'] + pt_transform_dict.get('roll_deg_offset',0)
        tp = pt_transform_dict['pitch_deg'] + pt_transform_dict.get('pitch_deg_offset',0)
        tyw = pt_transform_dict['yaw_deg'] + pt_transform_dict.get('yaw_deg_offset',0)
        th = pt_transform_dict['heading_deg'] + pt_transform_dict.get('heading_deg_offset',0)

        ##########################
        roll_deg = base_navpose_dict['roll_deg']
        pitch_deg = base_navpose_dict['pitch_deg']
        yaw_deg = base_navpose_dict['yaw_deg']


        [ar,ap,ayw]  = rotate_enu_angles([roll_deg, -1 * pitch_deg, 0 ],pan_deg + tyw,'z')

        [ptr,ptp,pty] = [0, tilt_deg, 0 ]
        [ptr,ptp,pty] = rotate_enu_angles([ptr,ptp,pty],pan_deg - tyw,'z')

        navpose_dict['pan_tilt_roll_deg'] = clean_angle(ptr + ar + tr)
        navpose_dict['pan_tilt_pitch_deg'] = clean_angle(ptp + -1 * ap + tp)
        navpose_dict['pan_tilt_yaw_deg'] = clean_angle(yaw_deg  + ayw + pty + pan_deg - tyw)


        ##########################
        roll_deg_per_sec = base_navpose_dict['roll_deg_per_sec']
        pitch_deg_per_sec = base_navpose_dict['pitch_deg_per_sec']
        yaw_deg_per_sec = base_navpose_dict['yaw_deg_per_sec']

        [arr,apr,aywr]  = rotate_enu_angles([roll_deg_per_sec, -1 * pitch_deg_per_sec, 0 ],pan_deg_per_sec,'z')
        #logger.log_warn("Got pt z dps rotate arr,apr,aywr", data = [yaw_deg_per_sec, arr,apr,aywr], throttle_s = 5.0)
        # [arr,apr,aywr]  = rotate_enu_angles([arr,apr,0],pan_deg_per_sec,'x')    
        # #logger.log_warn("Got pt x dps rotate  arr,apr,aywr", data = [yaw_deg_per_sec, arr,apr,aywr], throttle_s = 5.0)
        # [arr,apr,aywr]  = rotate_enu_angles([arr,apr,0],pan_deg_per_sec,'y') 
        # #logger.log_warn("Got pt y dps rotate  arr,apr,aywr", data = [yaw_deg_per_sec, arr,apr,aywr], throttle_s = 5.0)

        [ptrr,ptpr,ptyr] = [0, tilt_deg_per_sec, 0 ]
        [ptrr,ptpr,ptyr] = rotate_enu_angles([ptr,ptp,pty],pan_deg_per_sec - tyw,'z')

        navpose_dict['pan_tilt_roll_deg_per_sec'] = clean_angle(ptrr + arr + tr)
        navpose_dict['pan_tilt_pitch_deg_per_sec'] = clean_angle(ptpr + -1 * apr + tp)
        navpose_dict['pan_tilt_yaw_deg_per_sec'] = clean_angle(yaw_deg_per_sec + ptyr + aywr)




        ##########################
        x_m = base_navpose_dict['x_m']
        y_m = base_navpose_dict['y_m']
        z_m = base_navpose_dict['z_m']

        [ax,ay,az] = [tx,ty,tz]
        [ax,ay,az]  = rotate_enu_point([ax,ay,az],tilt_deg + navpose_dict['transform']['pitch_deg'] ,'y')
        navpose_dict['pan_tilt_z_m'] = z_m + az

        [pax,pay,paz] = [tx,ty,tz]
        [pax,pay,paz]  = rotate_enu_point([pax,pay,paz],ptp ,'y')
        [pax,pay,paz]  = rotate_enu_point([pax,pay,paz],pan_deg - navpose_dict['transform']['yaw_deg'],'z')
        #logger.log_warn("Got pt [ptp,pax,pay,az]", data = [ptp,pax,pay,az], throttle_s = 5.0)
        navpose_dict['pan_tilt_x_m'] = x_m + pax
        navpose_dict['pan_tilt_y_m'] = y_m + pay
        

        ##########################
        if navpose_dict['has_location'] == True:
          cur_geo = GeoPoint()
          cur_geo.latitude = base_navpose_dict['latitude']
          cur_geo.longitude = base_navpose_dict['longitude']
          tr_geo = get_geopoint_at_enu_point(cur_geo,[navpose_dict['pan_tilt_x_m'],navpose_dict['pan_tilt_y_m'],navpose_dict['pan_tilt_z_m']])
          navpose_dict['pan_tilt_latitude'] = tr_geo.latitude
          navpose_dict['pan_tilt_longitude'] = tr_geo.longitude
          navpose_dict['pan_tilt_location_m_per_sec'] = base_navpose_dict['location_m_per_sec'] 


        if navpose_dict['has_heading'] == True:
       
          navpose_dict['pan_tilt_heading_deg'] = base_navpose_dict['heading_deg'] 
          navpose_dict['pan_tilt_heading_deg_per_sec'] = base_navpose_dict['heading_deg_per_sec'] 
          navpose_dict['pan_tilt_heading_m_per_sec'] = base_navpose_dict['heading_m_per_sec']

        if navpose_dict['has_altitude'] == True:
          navpose_dict['pan_tilt_altitude_m'] = base_navpose_dict['altitude_m'] + az
          navpose_dict['pan_tilt_altitude_m_per_sec'] = base_navpose_dict['altitude_m_per_sec']

        if navpose_dict['has_depth'] == True:
          navpose_dict['pan_tilt_depth_m'] = base_navpose_dict['depth_m'] - az
          navpose_dict['pan_tilt_depth_m_per_sec'] = base_navpose_dict['depth_m_per_sec']




                

        navpose_dict['pt_transform'] = pt_transform_dict           
      except Exception as e:
        success = False
        logger.log_warn("Failed to transfrom PT NavPose dict: " + str(e), throttle_s = 5.0)

  #logger.log_warn("Ending with yaw and pt yaw", data = [navpose_dict['yaw_deg'], navpose_dict['pan_tilt_yaw_deg']], throttle_s = 10)
  #logger.log_warn("Transformed NavPose", data = navpose_dict , throttle_s = 10)
  return navpose_dict






#######################
# NavPose Data Helper Functions
###########################################


def clean_angle(deg):
  if deg < -180:
    deg = 360 + deg
  elif deg > 180:
    deg = deg - 360
  return deg


def rotate_enu_point(xyz_vector, angle_deg, axis='z'):
    theta = np.radians(angle_deg)
    c, s = np.cos(theta), np.sin(theta)
    
    if axis == 'x': # East
        R = np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    elif axis == 'y': # North
        R = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    elif axis == 'z': # Up
        R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    else:
        raise ValueError("Axis must be 'x', 'y', or 'z'")
    new_vector = np.dot(R, xyz_vector).tolist()
    return new_vector


def rotate_enu_angles(rpy_vector, angle_deg, axis='z'):
    theta = np.radians(angle_deg)
    c, s = np.cos(theta), np.sin(theta)
    
    if axis == 'x': # East
        R = np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    elif axis == 'y': # North
        R = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    elif axis == 'z': # Up
        R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    else:
        raise ValueError("Axis must be 'x', 'y', or 'z'")
    new_vector = np.dot(R, rpy_vector).tolist()

    return new_vector


def get_navpose_from_dict(npdata_dict, transform_dict = None):

  navpose = copy.deepcopy(BLANK_NAVPOSE)
  navpose_dict = copy.deepcopy(BLANK_NAVPOSE_DICT)
  if npdata_dict is None:
    return navpose
  
  for key in navpose_dict.keys():
    if key in npdata_dict.keys():
      try:
        if int(float(npdata_dict[key])) == -999:
          npdata_dict[key] = 0
      except:
        pass

  try:
    navpose_dict['timestamp'] = npdata_dict.get('timestamp',nepi_utils.get_time())
    navpose_dict['navpose_frame'] = npdata_dict['navpose_frame']
    navpose_dict['navpose_description'] = npdata_dict['navpose_description']
    navpose_dict['frame_nav'] = npdata_dict['frame_nav']
    navpose_dict['frame_altitude'] = npdata_dict['frame_altitude']
    navpose_dict['frame_depth'] = npdata_dict['frame_depth']
    navpose_dict['geoid_height_meters'] = npdata_dict['geoid_height_meters']


    navpose_dict['pan_deg'] = npdata_dict['pan_deg']
    navpose_dict['tilt_deg'] = npdata_dict['tilt_deg']
    navpose_dict['pan_deg_per_sec'] = npdata_dict['pan_deg_per_sec']
    navpose_dict['tilt_deg_per_sec'] = npdata_dict['tilt_deg_per_sec']

    prefix = ''
    if npdata_dict.get('has_pan_tilt',False) == True:
      prefix = 'pan_tilt_'
    navpose_dict['latitude'] = npdata_dict[prefix + 'latitude']
    navpose_dict['longitude'] = npdata_dict[prefix + 'longitude']
    navpose_dict['location_m_per_sec'] = npdata_dict[prefix + 'location_m_per_sec']
  
    navpose_dict['heading_deg'] = npdata_dict[prefix + 'heading_deg']
    navpose_dict['heading_deg_per_sec'] = npdata_dict[prefix + 'heading_deg_per_sec']
    navpose_dict['heading_m_per_sec'] = npdata_dict[prefix + 'heading_m_per_sec']
  
    navpose_dict['roll_deg'] = npdata_dict[prefix + 'roll_deg']
    navpose_dict['pitch_deg'] = npdata_dict[prefix + 'pitch_deg']
    navpose_dict['yaw_deg'] = npdata_dict[prefix + 'yaw_deg']
    navpose_dict['roll_deg_per_sec'] = npdata_dict[prefix + 'roll_deg_per_sec']
    navpose_dict['pitch_deg_per_sec'] = npdata_dict[prefix + 'pitch_deg_per_sec']
    navpose_dict['yaw_deg_per_sec'] = npdata_dict[prefix + 'yaw_deg_per_sec']
  
    navpose_dict['x_m'] = npdata_dict[prefix + 'x_m']
    navpose_dict['y_m'] = npdata_dict[prefix + 'y_m']
    navpose_dict['z_m'] = npdata_dict[prefix + 'z_m']
    navpose_dict['x_m_per_sec'] = npdata_dict[prefix + 'x_m_per_sec']
    navpose_dict['y_m_per_sec'] = npdata_dict[prefix + 'y_m_per_sec']
    navpose_dict['z_m_per_sec'] = npdata_dict[prefix + 'z_m_per_sec']
    
    navpose_dict['altitude_m'] = npdata_dict[prefix + 'altitude_m']
    navpose_dict['altitude_m_per_sec'] = npdata_dict[prefix + 'altitude_m_per_sec']
    
    navpose_dict['depth_m'] = npdata_dict[prefix + 'depth_m']
    navpose_dict['depth_m_per_sec'] = npdata_dict[prefix + 'depth_m_per_sec']
    
    npt_dict = transform_navpose_dict(navpose_dict,transform_dict)

    for key in navpose.keys():
      navpose[key] = npt_dict[key]
   
  except Exception as e:
    logger.log_warn("Failed to Get NavPose From Dict: " + str(e), throttle_s = 5.0)
    return navpose

  
  return navpose



def get_sourcepose_from_dict(npdata_dict, transform_dict = None):

  source_dict = copy.deepcopy(BLANK_NAVPOSE_DICT)
  sourcepose = copy.deepcopy(BLANK_NAVPOSE)
 
  if npdata_dict is None:
    return sourcepose

  for key in source_dict.keys():
    if key in npdata_dict.keys():
      try:
        if int(float(npdata_dict[key])) == -999:
          npdata_dict[key] = 0
      except:
        pass
      
  try:
     
      source_dict['timestamp'] = npdata_dict.get('timestamp',nepi_utils.get_time())
      source_dict['navpose_frame'] = npdata_dict['navpose_frame']
      source_dict['navpose_description'] = npdata_dict['navpose_description']
      source_dict['frame_nav'] = npdata_dict['frame_nav']
      source_dict['frame_altitude'] = npdata_dict['frame_altitude']
      source_dict['frame_depth'] = npdata_dict['frame_depth']
      source_dict['geoid_height_meters'] = npdata_dict['geoid_height_meters']


      source_dict['pan_deg'] = npdata_dict['pan_deg']
      source_dict['tilt_deg'] = npdata_dict['tilt_deg']
      source_dict['pan_deg_per_sec'] = npdata_dict['pan_deg_per_sec']
      source_dict['tilt_deg_per_sec'] = npdata_dict['tilt_deg_per_sec']

      prefix = ''
      if npdata_dict.get('has_pan_tilt',False) == True:
        prefix = 'pan_tilt_'

      source_dict['latitude'] = npdata_dict[prefix + 'latitude']
      source_dict['longitude'] = npdata_dict[prefix + 'longitude']
      source_dict['location_m_per_sec'] = npdata_dict[prefix + 'location_m_per_sec']
    
      source_dict['heading_deg'] = npdata_dict[prefix + 'heading_deg']
      source_dict['heading_deg_per_sec'] = npdata_dict[prefix + 'heading_deg_per_sec']
      source_dict['heading_m_per_sec'] = npdata_dict[prefix + 'heading_m_per_sec']
      
      source_dict['altitude_m'] = npdata_dict[prefix + 'altitude_m']
      source_dict['altitude_m_per_sec'] = npdata_dict[prefix + 'altitude_m_per_sec']
      
      source_dict['depth_m'] = npdata_dict[prefix + 'depth_m']
      source_dict['depth_m_per_sec'] = npdata_dict[prefix + 'depth_m_per_sec']
    

      source_dict['has_position'] = True
      if npdata_dict.get('has_pan_tilt', False) == True:
          x_m = npdata_dict.get('x_m',0)
          y_m = npdata_dict.get('y_m',0)
          yaw_deg = npdata_dict.get('pan_tilt_yaw_deg',0) - npdata_dict.get('yaw_deg',0)                
          [ax,ay,az]  = rotate_enu_point([x_m, y_m, 0 ],yaw_deg,'z')
          source_dict['x_m'] = ax
          source_dict['y_m'] = ay
          source_dict['z_m'] = npdata_dict.get('pan_tilt_z_m',0)
          #logger.log_warn("Stabilize Calc x y stab for yaw: " + str([ax, ay, yaw_deg ]) , throttle_s = 5)

          x_m_per_second = npdata_dict.get('x_m_per_second',0)
          y_m_per_second = npdata_dict.get('y_m_per_second',0)
          yaw_deg = npdata_dict.get('pan_tilt_yaw_deg',0) - npdata_dict.get('yaw_deg',0)                
          [ax,ay,az]  = rotate_enu_point([x_m_per_second, y_m_per_second, 0 ],yaw_deg,'z')
          source_dict['x_m_per_second'] = ax
          source_dict['y_m_per_second'] = ay
          source_dict['z_m_per_second'] = npdata_dict.get('pan_tilt_z_m_per_second',0)
  

      else:
          source_dict['x_m'] = npdata_dict.get('roll_deg',0)
          source_dict['y_m'] = npdata_dict.get('pitch_deg',0)
          source_dict['z_m'] = npdata_dict.get('yaw_deg',0)

          source_dict['x_m_per_second'] = npdata_dict.get('roll_deg_per_second',0)
          source_dict['y_m_per_second'] = npdata_dict.get('pitch_deg_per_second',0)
          source_dict['yaw_deg_per_second'] = npdata_dict.get('yaw_deg_per_second',0)


      source_dict['has_orientation'] = True
      if npdata_dict.get('has_pan_tilt', False) == True:
          roll_deg = npdata_dict.get('roll_deg',0)
          pitch_deg = npdata_dict.get('pitch_deg',0)
          yaw_deg = npdata_dict.get('pan_tilt_yaw_deg',0) - npdata_dict.get('yaw_deg',0)                
          [ar,ap,ayw]  = rotate_enu_angles([roll_deg, pitch_deg, 0 ],yaw_deg,'z')
          source_dict['roll_deg'] = ar
          source_dict['pitch_deg'] = npdata_dict.get('tilt_deg',0) - ap
          source_dict['yaw_deg'] = npdata_dict.get('pan_tilt_yaw_deg',0)
          #logger.log_warn("Got PT Source Oreantation: " + str([source_dict['roll_deg'], source_dict['pitch_deg'], source_dict['yaw_deg'] ]) , throttle_s = 5)

          roll_deg_per_second = npdata_dict.get('roll_deg_per_second',0)
          pitch_deg_per_second = npdata_dict.get('pitch_deg_per_second',0)
          yaw_deg = npdata_dict.get('pan_tilt_yaw_deg',0) - npdata_dict.get('yaw_deg',0)                
          [ar,ap,ayw]  = rotate_enu_angles([roll_deg_per_second, pitch_deg_per_second, 0 ],yaw_deg,'z')
          source_dict['roll_deg_per_second'] = ar
          source_dict['pitch_deg_per_second'] = - ap
          source_dict['yaw_deg_per_second'] = npdata_dict.get('pan_tilt_yaw_deg_per_second',0)
         

      else:
          source_dict['roll_deg'] = npdata_dict.get('roll_deg',0)
          source_dict['pitch_deg'] = npdata_dict.get('pitch_deg',0)
          source_dict['yaw_deg'] = npdata_dict.get('yaw_deg',0)
          #logger.log_warn("Got Source Oreantation: " + str([source_dict['roll_deg'], source_dict['pitch_deg'], source_dict['yaw_deg'] ]) , throttle_s = 5)
          source_dict['roll_deg_per_second'] = npdata_dict.get('roll_deg_per_second',0)
          source_dict['pitch_deg_per_second'] = npdata_dict.get('pitch_deg_per_second',0)
          source_dict['yaw_deg_per_second'] = npdata_dict.get('yaw_deg_per_second',0)

          
      
      npt_dict = transform_navpose_dict(source_dict,transform_dict)

      for key in sourcepose.keys():
        sourcepose[key] = npt_dict[key]
      #logger.log_warn("Got Source Pose Oreantation: " + str([sourcepose['roll_deg'], sourcepose['pitch_deg'], sourcepose['yaw_deg'] ]) , throttle_s = 5)
  except Exception as e:
    logger.log_warn("Failed to Get NavPose From Dict: " + str(e) , throttle_s = 5.0)
    return sourcepose

  
  return sourcepose



def get_navpose_orientation_enu_degs(navpose_response):
  # Set current orientation vector (roll, pitch, yaw) in degrees enu frame
  orientation_enu_degs = [-999,-999,-999]
  if navpose_response is not None:
    if hasattr(navpose_response,'nav_pose'):
      navpose_msg = navpose_response.nav_pose
    elif hasattr(navpose_response,'timestamp'):
      navpose_msg = navpose_response
    else:
      return orientation_enu_degs
  pose_enu_o = navpose_msg.odom.pose.pose.orientation
  xyzw_enu_o = list([pose_enu_o.x,pose_enu_o.y,pose_enu_o.z,pose_enu_o.w])
  rpy_enu_d = convert_quat2rpy(xyzw_enu_o)
  orientation_enu_degs = [rpy_enu_d[0],rpy_enu_d[1],rpy_enu_d[2]]
  return orientation_enu_degs

def get_navpose_orientation_ned_degs(navpose_response):
  # Set current orientation vector (roll, pitch, yaw) in degrees ned frame +-180
  orientation_ned_degs = [-999,-999,-999]
  if navpose_response is not None:
    if hasattr(navpose_response,'nav_pose'):
      navpose_msg = navpose_response.nav_pose
    elif hasattr(navpose_response,'timestamp'):
      navpose_msg = navpose_response
    else:
      return orientation_ned_degs
  pose_enu_o = navpose_msg.odom.pose.pose.orientation
  xyzw_enu_o = list([pose_enu_o.x,pose_enu_o.y,pose_enu_o.z,pose_enu_o.w])
  rpy_enu_d = convert_quat2rpy(xyzw_enu_o)
  yaw_ned_d = convert_yaw_enu2ned(rpy_enu_d[2])
  rpy_ned_d = [rpy_enu_d[0],rpy_enu_d[1],yaw_ned_d]
  orientation_ned_degs = [rpy_ned_d[0],rpy_ned_d[1],rpy_ned_d[2]]
  return orientation_ned_degs

def get_navpose_position_enu_m(navpose_response):
  # Set current position vector (x, y, z) in meters enu frame
  position_enu_m = [-999,-999,-999]
  if navpose_response is not None:
    if hasattr(navpose_response,'nav_pose'):
      navpose_msg = navpose_response.nav_pose
    elif hasattr(navpose_response,'timestamp'):
      navpose_msg = navpose_response
    else:
      return position_enu_m
  pose_enu_p = navpose_msg.odom.pose.pose.position
  position_enu_m = [pose_enu_p.x, pose_enu_p.y, pose_enu_p.z]
  return position_enu_m

def get_navpose_position_ned_m(navpose_response):
  # Set current position vector (x, y, z) in meters ned frame
  position_ned_m = [-999,-999,-999]
  if navpose_response is not None:
    if hasattr(navpose_response,'nav_pose'):
      navpose_msg = navpose_response.nav_pose
    elif hasattr(navpose_response,'timestamp'):
      navpose_msg = navpose_response
    else:
      return position_ned_m
  pose_enu_p = navpose_msg.odom.pose.pose.position
  position_ned_m = [pose_enu_p.y, pose_enu_p.x, -pose_enu_p.z]
  return position_ned_m


def get_navpose_location_wgs84_geo(navpose_response): 
  # Set current location vector (lat, long, altitude) in geopoint data with AMSL height
  location_wgs84_geo = [-999,-999,-999]
  if navpose_response is not None:
    if hasattr(navpose_response,'nav_pose'):
      navpose_msg = navpose_response.nav_pose
    elif hasattr(navpose_response,'timestamp'):
      navpose_msg = navpose_response
    else:
      return location_wgs84_geo
  fix_wgs84 = navpose_msg.fix
  location_wgs84_geo =  [fix_wgs84.latitude,fix_wgs84.longitude,fix_wgs84.altitude]
  return location_wgs84_geo


def get_navpose_location_amsl_geo(navpose_response):  
  # Set current location vector (lat, long, altitude) in geopoint data with AMSL height
  location_amsl_geo = [-999,-999,-999]
  if navpose_response is not None:
    if hasattr(navpose_response,'nav_pose'):
      navpose_msg = navpose_response.nav_pose
    elif hasattr(navpose_response,'timestamp'):
      navpose_msg = navpose_response
    else:
      return location_amsl_geo
  geoid_height = get_navpose_geoid_height(navpose_response)
  fix_wgs84 = navpose_msg.fix
  # AMSL = ellipsoid height - N (N = geoid height above the ellipsoid)
  location_amsl_geo =  [fix_wgs84.latitude,fix_wgs84.longitude,(fix_wgs84.altitude - geoid_height)]
  return location_amsl_geo

def get_navpose_geoid_height(navpose_response):
  # Set current location vector (lat, long, altitude) in geopoint data with WGS84 height
  geoid_height = -999
  if navpose_response is not None:
    if hasattr(navpose_response,'nav_pose'):
      navpose_msg = navpose_response.nav_pose
    elif hasattr(navpose_response,'timestamp'):
      navpose_msg = navpose_response
    else:
      return geoid_height
  fix_wgs84 = navpose_msg.fix
  single_position=LatLon(fix_wgs84.latitude,fix_wgs84.longitude)
  geoid_height = ginterpolator(single_position)
  geoid_height =  geoid_height
  return geoid_height
  
def get_navpose_track_msg_from_dict(navpose_dict):
    track = BLANK_NAVPOSE_TRACK_DICT
    for key in track.keys():
        if key in navpose_dict.keys():
            track[key] = navpose_dict[key]
    track_msg = NavPoseTrack()
    logger.log_debug("Got NavPoseTrack msg: " + str(track_msg), throttle_s = 5.0)
    timestamp = nepi_utils.get_time() 
    track_msg.timestamp = timestamp
    track_msg.date_time = nepi_utils.get_datetime_str_from_timestamp(timestamp)
    track_msg.latitude = track['latitude']
    track_msg.longitude = track['longitude']
    track_msg.heading_deg = track['heading_deg']
    track_msg.roll_deg = track['roll_deg']
    track_msg.pitch_deg = track['pitch_deg']
    track_msg.yaw_deg = track['yaw_deg']
    track_msg.altitude_m = track['altitude_m']
    track_msg.depth_m = track['depth_m']
    track_msg.has_pan_tilt = track['has_pan_tilt']
    track_msg.time_pan_tilt = track['time_pan_tilt']
    track_msg.pan_deg = track['pan_deg']
    track_msg.tilt_deg = track['tilt_deg']
    return track_msg


def get_navpose_geoid_height_at_geopoint(geopoint):
  single_position=LatLon(geopoint.latitude,geopoint.longitude)
  geoid_height = ginterpolator(single_position)
  geoid_height =  geoid_height
  return geoid_height
  

def get_xyz_from_rangebearings(range_m, azimuth_deg, elevation_deg):
    """
    Convert Range, Azimuth, and Elevation to East, North, Up (ENU) coordinates.

    Parameters:
    rng (float or array): Slant range (distance) to target.
    azimuth_deg (float or array): Azimuth angle (clockwise from North).
    elevation_deg (float or array): Elevation angle (upward from horizontal plane).
    deg (bool): If True, angles are in degrees. If False, in radians.

    Returns:
    tuple: (east, north, up) coordinates in the same units as rng.
    """
    azimuth_rad = np.radians(azimuth_deg)
    elevation_rad = np.radians(elevation_deg)

    # Project slant range onto the horizontal (East-North) plane
    ground_range = range_m * np.cos(elevation_rad)

    x_m = ground_range * np.sin(azimuth_rad)
    y_m = ground_range * np.cos(azimuth_rad)
    z_m = range_m * np.sin(elevation_rad)

    return x_m, y_m, z_m


### Function to get new latlong at body relative point
def get_geopoint_at_body_point(cur_geopoint_geo, cur_bearing_enu_deg, point_body_m):
  # cur_geopoint_geo is list [Lat,Long,Alt] with Alt passed through
  earth_radius_km = 6378.137
  earth_circ_m = np.float64(2 * math.pi * earth_radius_km*1000)
  # Work on a copy so the caller's point list is not modified below
  point_body_m = list(point_body_m)
  # Calculate bearing in NED frame
  point_body_m[1] = - point_body_m[1] # adjust for y = right frame from body y left frame.
  cur_bearing_ned_deg = convert_yaw_enu2ned(cur_bearing_enu_deg)
  point_bearing_ned_deg = cur_bearing_ned_deg + math.degrees(math.atan2(point_body_m[1],point_body_m[0]))
  point_bearing_ned_rad = math.radians(point_bearing_ned_deg)
  # Calculate distances NED frame
  delta_body_m = math.sqrt(point_body_m[0]**2+point_body_m[1]**2)
  delta_x_ned_m = delta_body_m * math.cos(point_bearing_ned_rad) # north:pos,south:neg
  delta_y_ned_m = delta_body_m * math.sin(point_bearing_ned_rad) # east:pos,west:neg
  # Calculate New Lat Position
  cur_lat = cur_geopoint_geo.latitude
  m_per_lat = np.float64(earth_circ_m/360)
  delta_lat = delta_x_ned_m / m_per_lat
  new_lat = cur_lat + delta_lat
  # Calculate New Long Position
  cur_long = cur_geopoint_geo.longitude
  m_per_long = m_per_lat * math.cos(math.radians(cur_lat)) 
  delta_long = delta_y_ned_m / m_per_long
  new_long = cur_long + delta_long
  #logger.log_info(point_body_m)
  #logger.log_info(cur_bearing_ned_deg)
  #logger.log_info(point_bearing_ned_deg)
  #logger.log_info(delta_x_ned_m)
  #logger.log_info(delta_y_ned_m)
  #logger.log_info(cur_geopoint_geo.latitude)
  #logger.log_info(new_lat)
  #logger.log_info(cur_geopoint_geo.longitude)
  #logger.log_info(new_long)


  # Return New Geo Position
  new_geopoint_geo=GeoPoint()
  new_geopoint_geo.latitude = new_lat
  new_geopoint_geo.longitude = new_long
  new_geopoint_geo.altitude = cur_geopoint_geo.altitude
  return  new_geopoint_geo


  ### Function to get new latlong at body relative point
def get_geopoint_at_enu_point(cur_geopoint_geo, point_enu_m):
  # cur_geopoint_geo is list [Lat,Long,Alt] with Alt passed through
  earth_radius_km = 6378.137
  earth_circ_m = np.float64(2 * math.pi * earth_radius_km*1000)
  # Calculate point in NED frame
  delta_x_ned_m = point_enu_m[1] # north:pos,south:neg
  delta_y_ned_m = point_enu_m[0] # east:pos,west:neg
  # Calculate New Lat Position
  cur_lat = cur_geopoint_geo.latitude
  m_per_lat = np.float64(earth_circ_m/360)
  delta_lat = delta_x_ned_m / m_per_lat
  new_lat = cur_lat + delta_lat
  # Calculate New Long Position
  cur_long = cur_geopoint_geo.longitude
  m_per_long = m_per_lat * math.cos(math.radians(cur_lat)) 
  delta_long = delta_y_ned_m / m_per_long
  new_long = cur_long + delta_long
  #logger.log_info(point_enu_m)
  #logger.log_info(delta_x_ned_m)
  #logger.log_info(delta_y_ned_m)
  #logger.log_info(cur_geopoint_geo.latitude)
  #logger.log_info(new_lat)
  #logger.log_info(cur_geopoint_geo.longitude)
  #logger.log_info(new_long)


  # Return New Geo Position
  new_geopoint_geo=GeoPoint()
  new_geopoint_geo.latitude = new_lat
  new_geopoint_geo.longitude = new_long
  new_geopoint_geo.altitude = cur_geopoint_geo.altitude + point_enu_m[2]
  return  new_geopoint_geo


def get_range_from_depth_enu(depth_m, pitch_deg = 0, yaw_deg = 0):
    if depth_m == -999 or pitch_deg == -999 or yaw_deg == -999:
        return depth_m

    theta_x = np.deg2rad(yaw_deg)
    theta_y = np.deg2rad(pitch_deg)

    range_m = depth_m * np.sqrt(1.0 + np.tan(theta_x) ** 2 + np.tan(theta_y) ** 2)
    return range_m

### Function to get distance between two geo latlong locations
def get_distance_from_geopoints(geopoint1,geopoint2):
  lat1 = math.radians(geopoint1[0])
  lon1 = math.radians(geopoint1[1])

  lat2 = math.radians(geopoint2[0])
  lon2 = math.radians(geopoint2[1])

  # Haversine formula 
  dlon = (lon2 - lon1)
  dlat = (lat2 - lat1)
  a = math.sin(dlat / 2)**2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2)**2
  c = 2 * math.asin(math.sqrt(a))

  # Radius of earth in kilometers. Use 3956 for miles
  r = 6371
  xy_m=c*r*1000
  altitude_m = abs(geopoint1[2]-geopoint2[2])
  distance_m = math.sqrt(altitude_m**2 + xy_m**2)
  #logger.log_info("Moving : " + "%.2f" % (xy_m) + " meters in xy plane")
  #logger.log_info("Moving : " + "%.2f" % (altitude_m) + " meters in z axis")
  #logger.log_info("Moving : " + "%.2f" % (distance_m) + " total meters")
 
  # calculate the result
  return(distance_m)
  
### Function to get point between two geo latlong locations
def get_point_from_geopoints(geopoint1,geopoint2,heading_deg):
  lat1 = math.radians(geopoint1[0])
  lat2 = math.radians(geopoint2[0])
  lon1 = math.radians(geopoint1[1])
  lon2 = math.radians(geopoint2[1])
  # Haversine formula 
  dlon = (lon2 - lon1)
  dlat = (lat2 - lat1)
  a = math.sin(dlat / 2)**2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2)**2
  c = 2 * math.asin(math.sqrt(a))

  
  # Radius of earth in kilometers. Use 3956 for miles
  point_bearing_ned_rad = math.radians(heading_deg)
  r = 6371
  xy_m=c*r*1000
  delta_x_ned_m = xy_m * math.cos(point_bearing_ned_rad) # north:pos,south:neg
  delta_y_ned_m = xy_m * math.sin(point_bearing_ned_rad) # east:pos,west:neg
  delta_altitude_m = abs(geopoint1[2]-geopoint2[2])

  return delta_x_ned_m,delta_y_ned_m,delta_altitude_m

#######################
# NavPose Conversion Functions
###########################################


def convert_navpose_dict2msg(npdata_dict, timestamp = None, name = None, description = None):

  navpose_dict = copy.deepcopy(BLANK_NAVPOSE_DICT)
  if npdata_dict is None:
    npdata_dict = dict()

  for key in navpose_dict.keys():
    if key in npdata_dict.keys():
      try:
        if int(float(npdata_dict[key])) == -999:
          npdata_dict[key] = 0
      except:
        pass
      navpose_dict[key] = npdata_dict[key]


  if timestamp is None:
    timestamp = nepi_utils.get_time()
  npdata_msg = None

  if name is not None:
    navpose_dict['navpose_frame'] = str(name)
  if description is not None:
    navpose_dict['navpose_description'] = str(description)
 

  np_msg = NavPose()
  np_msg.timestamp = timestamp
  np_msg.navpose_frame = navpose_dict['navpose_frame']
  np_msg.navpose_description = navpose_dict['navpose_description']
  np_msg.frame_nav = navpose_dict['frame_nav']
  np_msg.frame_altitude = navpose_dict['frame_altitude']
  np_msg.frame_depth = navpose_dict['frame_depth']

  np_msg.geoid_height_meters = navpose_dict['geoid_height_meters']
  np_msg.transform = convert_transform_dict2msg(navpose_dict['transform'])

  np_msg.has_heading = navpose_dict['has_heading']
  np_msg.time_heading = navpose_dict['time_heading'] if np_msg.has_heading else 0.0
  np_msg.heading_deg = round(navpose_dict['heading_deg'],3) if np_msg.has_heading else -999
  np_msg.heading_deg_per_sec = round(navpose_dict['heading_deg_per_sec'],3) if np_msg.has_heading else -999
  np_msg.heading_m_per_sec = round(navpose_dict['heading_m_per_sec'],3) if np_msg.has_heading else -999

  np_msg.has_orientation = navpose_dict['has_orientation']
  np_msg.time_orientation = navpose_dict['time_orientation'] if np_msg.has_orientation else 0.0
  np_msg.roll_deg = round(navpose_dict['roll_deg'],3) if np_msg.has_orientation else -999
  np_msg.pitch_deg = round(navpose_dict['pitch_deg'],3) if np_msg.has_orientation else -999
  np_msg.yaw_deg = round(navpose_dict['yaw_deg'],3) if np_msg.has_orientation else -999
  np_msg.roll_deg_per_sec = round(navpose_dict['roll_deg_per_sec'],3) if np_msg.has_orientation else -999
  np_msg.pitch_deg_per_sec = round(navpose_dict['pitch_deg_per_sec'],3) if np_msg.has_orientation else -999
  np_msg.yaw_deg_per_sec = round(navpose_dict['yaw_deg_per_sec'],3) if np_msg.has_orientation else -999

  np_msg.has_position = navpose_dict['has_position']
  np_msg.time_position = navpose_dict['time_position'] if np_msg.has_position else 0.0
  np_msg.x_m = round(navpose_dict['x_m'],3) if np_msg.has_position else -999
  np_msg.y_m = round(navpose_dict['y_m'],3) if np_msg.has_position else -999
  np_msg.z_m = round(navpose_dict['z_m'],3) if np_msg.has_position else -999
  np_msg.has_velocity = (navpose_dict['has_velocity'] == True)
  np_msg.time_velocity = navpose_dict['time_velocity'] if np_msg.has_velocity else 0.0
  np_msg.x_m_per_sec = round(navpose_dict['x_m_per_sec'],3) if np_msg.has_velocity else -999
  np_msg.y_m_per_sec = round(navpose_dict['y_m_per_sec'],3) if np_msg.has_velocity else -999
  np_msg.z_m_per_sec = round(navpose_dict['z_m_per_sec'],3) if np_msg.has_velocity else -999

  np_msg.has_location = navpose_dict['has_location']
  np_msg.time_location = navpose_dict['time_location'] if np_msg.has_location else 0.0
  np_msg.latitude = navpose_dict['latitude'] if np_msg.has_location else -999
  np_msg.longitude = navpose_dict['longitude'] if np_msg.has_location else -999
  np_msg.location_m_per_sec = navpose_dict['location_m_per_sec'] if np_msg.has_location else -999

  np_msg.has_altitude = navpose_dict['has_altitude']
  np_msg.time_altitude = navpose_dict['time_altitude'] if np_msg.has_altitude else 0.0
  np_msg.altitude_m = round(navpose_dict['altitude_m'],3) if np_msg.has_altitude else -999
  np_msg.altitude_m_per_sec = round(navpose_dict['altitude_m_per_sec'],3) if np_msg.has_altitude else -999

  np_msg.has_depth = navpose_dict['has_depth']
  np_msg.time_depth = navpose_dict['time_depth'] if np_msg.has_depth else 0.0
  np_msg.depth_m = round(navpose_dict['depth_m'],3) if np_msg.has_depth else -999
  np_msg.depth_m_per_sec = round(navpose_dict['depth_m_per_sec'],3) if np_msg.has_depth else -999

  np_msg.has_pan_tilt = navpose_dict['has_pan_tilt']
  np_msg.time_pan_tilt = navpose_dict['time_pan_tilt'] if np_msg.has_pan_tilt else 0.0
  np_msg.pt_transform = convert_transform_dict2msg(navpose_dict['pt_transform'])
  np_msg.pan_deg = round(navpose_dict['pan_deg'],3) if np_msg.has_pan_tilt else -999
  np_msg.tilt_deg = round(navpose_dict['tilt_deg'],3) if np_msg.has_pan_tilt else -999
  np_msg.pan_deg_per_sec = round(navpose_dict['pan_deg_per_sec'],3) if np_msg.has_pan_tilt else -999
  np_msg.tilt_deg_per_sec = round(navpose_dict['tilt_deg_per_sec'],3) if np_msg.has_pan_tilt else -999

  np_msg.pan_tilt_latitude = round(navpose_dict['pan_tilt_latitude'],3) if np_msg.has_pan_tilt else 0.0
  np_msg.pan_tilt_longitude = round(navpose_dict['pan_tilt_longitude'],3) if np_msg.has_pan_tilt else 0.0
  np_msg.pan_tilt_location_m_per_sec = round(navpose_dict['pan_tilt_location_m_per_sec'],3) if np_msg.has_pan_tilt else 0.0

  np_msg.pan_tilt_heading_deg = round(navpose_dict['pan_tilt_heading_deg'],3) if np_msg.has_pan_tilt else 0.0
  np_msg.pan_tilt_heading_deg_per_sec = round(navpose_dict['pan_tilt_heading_deg_per_sec'],3) if np_msg.has_pan_tilt else 0.0
  np_msg.pan_tilt_heading_m_per_sec = round(navpose_dict['pan_tilt_heading_m_per_sec'],3) if np_msg.has_pan_tilt else 0.0

  np_msg.pan_tilt_x_m = round(navpose_dict['pan_tilt_x_m'],3) if np_msg.has_pan_tilt else 0.0
  np_msg.pan_tilt_y_m = round(navpose_dict['pan_tilt_y_m'],3) if np_msg.has_pan_tilt else 0.0
  np_msg.pan_tilt_z_m = round(navpose_dict['pan_tilt_z_m'],3) if np_msg.has_pan_tilt else 0.0
  np_msg.pan_tilt_x_m_per_sec = round(navpose_dict['pan_tilt_x_m_per_sec'],3) if np_msg.has_pan_tilt else 0.0
  np_msg.pan_tilt_y_m_per_sec = round(navpose_dict['pan_tilt_y_m_per_sec'],3) if np_msg.has_pan_tilt else 0.0
  np_msg.pan_tilt_z_m_per_sec = round(navpose_dict['pan_tilt_z_m_per_sec'],3) if np_msg.has_pan_tilt else 0.0

  np_msg.pan_tilt_roll_deg = round(navpose_dict['pan_tilt_roll_deg'],3) if np_msg.has_pan_tilt else 0.0
  np_msg.pan_tilt_pitch_deg = round(navpose_dict['pan_tilt_pitch_deg'],3) if np_msg.has_pan_tilt else 0.0
  np_msg.pan_tilt_yaw_deg = round(navpose_dict['pan_tilt_yaw_deg'],3) if np_msg.has_pan_tilt else 0.0
  np_msg.pan_tilt_roll_deg_per_sec = round(navpose_dict['pan_tilt_roll_deg_per_sec'],3) if np_msg.has_pan_tilt else 0.0
  np_msg.pan_tilt_pitch_deg_per_sec = round(navpose_dict['pan_tilt_pitch_deg_per_sec'],3) if np_msg.has_pan_tilt else 0.0
  np_msg.pan_tilt_yaw_deg_per_sec = round(navpose_dict['pan_tilt_yaw_deg_per_sec'],3) if np_msg.has_pan_tilt else 0.0

  np_msg.pan_tilt_altitude_m = round(navpose_dict['pan_tilt_altitude_m'],3) if np_msg.has_pan_tilt else 0.0
  np_msg.pan_tilt_altitude_m_per_sec = round(navpose_dict['pan_tilt_altitude_m_per_sec'],3) if np_msg.has_pan_tilt else 0.0

  np_msg.pan_tilt_depth_m = round(navpose_dict['pan_tilt_depth_m'],3) if np_msg.has_pan_tilt else 0.0
  np_msg.pan_tilt_depth_m_per_sec = round(navpose_dict['pan_tilt_depth_m_per_sec'],3) if np_msg.has_pan_tilt else 0.0


  #logger.log_warn("Created NavPose msg", data = np_msg, throttle_s = 5.0)
  return np_msg


def convert_navpose_msg2dict(np_msg):
  if np_msg is None:
    return None
  try:
    npdata_dict = copy.deepcopy(BLANK_NAVPOSE_DICT)
    npdata_dict['timestamp'] = np_msg.timestamp
    npdata_dict['navpose_frame'] = np_msg.navpose_frame
    npdata_dict['navpose_description'] = np_msg.navpose_description
    npdata_dict['frame_nav'] = np_msg.frame_nav
    npdata_dict['frame_altitude'] = np_msg.frame_altitude
    npdata_dict['frame_depth'] = np_msg.frame_depth
    npdata_dict['geoid_height_meters'] = np_msg.geoid_height_meters
    npdata_dict['transform'] = nepi_sdk.convert_msg2dict(np_msg.transform)

    npdata_dict['has_location'] = np_msg.has_location
    npdata_dict['time_location'] = np_msg.time_location
    npdata_dict['latitude'] = np_msg.latitude
    npdata_dict['longitude'] = np_msg.longitude
    npdata_dict['location_m_per_sec'] = np_msg.location_m_per_sec

    npdata_dict['has_heading'] = np_msg.has_heading
    npdata_dict['time_heading'] = np_msg.time_heading
    npdata_dict['heading_deg'] = np_msg.heading_deg
    npdata_dict['heading_deg_per_sec'] = np_msg.heading_deg_per_sec
    npdata_dict['heading_m_per_sec'] = np_msg.heading_m_per_sec

    npdata_dict['has_orientation'] = np_msg.has_orientation
    npdata_dict['time_orientation'] = np_msg.time_orientation
    npdata_dict['roll_deg'] = np_msg.roll_deg
    npdata_dict['pitch_deg'] = np_msg.pitch_deg
    npdata_dict['yaw_deg'] = np_msg.yaw_deg
    npdata_dict['roll_deg_per_sec'] = np_msg.roll_deg_per_sec
    npdata_dict['pitch_deg_per_sec'] = np_msg.pitch_deg_per_sec
    npdata_dict['yaw_deg_per_sec'] = np_msg.yaw_deg_per_sec

    npdata_dict['has_position'] = np_msg.has_position
    npdata_dict['time_position'] = np_msg.time_position
    npdata_dict['x_m'] = np_msg.x_m
    npdata_dict['y_m'] = np_msg.y_m
    npdata_dict['z_m'] = np_msg.z_m

    npdata_dict['has_velocity'] = np_msg.has_velocity
    npdata_dict['time_velocity'] = np_msg.time_velocity
    npdata_dict['x_m_per_sec'] = np_msg.x_m_per_sec
    npdata_dict['y_m_per_sec'] = np_msg.y_m_per_sec
    npdata_dict['z_m_per_sec'] = np_msg.z_m_per_sec

    npdata_dict['has_altitude'] = np_msg.has_altitude
    npdata_dict['time_altitude'] = np_msg.time_altitude
    npdata_dict['altitude_m'] = np_msg.altitude_m
    npdata_dict['altitude_m_per_sec'] = np_msg.altitude_m_per_sec

    npdata_dict['has_depth'] = np_msg.has_depth
    npdata_dict['time_depth'] = np_msg.time_depth
    npdata_dict['depth_m'] = np_msg.depth_m
    npdata_dict['depth_m_per_sec'] = np_msg.depth_m_per_sec

    npdata_dict['has_pan_tilt'] = np_msg.has_pan_tilt
    npdata_dict['pt_transform'] = nepi_sdk.convert_msg2dict(np_msg.pt_transform)
    npdata_dict['pan_deg'] = np_msg.pan_deg
    npdata_dict['tilt_deg'] = np_msg.tilt_deg
    npdata_dict['pan_deg_per_sec'] = np_msg.pan_deg
    npdata_dict['tilt_deg_per_sec'] = np_msg.tilt_deg    

    npdata_dict['pan_tilt_latitude'] = np_msg.pan_tilt_latitude
    npdata_dict['pan_tilt_longitude'] = np_msg.pan_tilt_longitude
    npdata_dict['pan_tilt_location_m_per_sec'] = np_msg.pan_tilt_location_m_per_sec
    npdata_dict['pan_tilt_heading_deg'] = np_msg.pan_tilt_heading_deg
    npdata_dict['pan_tilt_heading_deg_per_sec'] = np_msg.pan_tilt_heading_deg_per_sec
    npdata_dict['pan_tilt_heading_m_per_sec'] = np_msg.pan_tilt_heading_m_per_sec

    npdata_dict['pan_tilt_roll_deg'] = np_msg.pan_tilt_roll_deg
    npdata_dict['pan_tilt_pitch_deg'] = np_msg.pan_tilt_pitch_deg
    npdata_dict['pan_tilt_yaw_deg'] = np_msg.pan_tilt_yaw_deg
    npdata_dict['pan_tilt_roll_deg_per_sec'] = np_msg.pan_tilt_roll_deg_per_sec
    npdata_dict['pan_tilt_pitch_deg_per_sec'] = np_msg.pan_tilt_pitch_deg_per_sec
    npdata_dict['pan_tilt_yaw_deg_per_sec'] = np_msg.pan_tilt_yaw_deg_per_sec

    npdata_dict['pan_tilt_x_m'] = np_msg.pan_tilt_x_m
    npdata_dict['pan_tilt_y_m'] = np_msg.pan_tilt_y_m
    npdata_dict['pan_tilt_z_m'] = np_msg.pan_tilt_z_m
    npdata_dict['pan_tilt_x_m_per_sec'] = np_msg.pan_tilt_x_m_per_sec
    npdata_dict['pan_tilt_y_m_per_sec'] = np_msg.pan_tilt_y_m_per_sec
    npdata_dict['pan_tilt_z_m_per_sec'] = np_msg.pan_tilt_z_m_per_sec

    npdata_dict['pan_tilt_altitude_m'] = np_msg.pan_tilt_altitude_m
    npdata_dict['pan_tilt_altitude_m_per_sec'] = np_msg.pan_tilt_altitude_m_per_sec

    npdata_dict['pan_tilt_depth_m'] = np_msg.pan_tilt_depth_m
    npdata_dict['pan_tilt_depth_m_per_sec'] = np_msg.pan_tilt_depth_m_per_sec

  except Exception as e:
    logger.log_warn("Failed to convert NavPose msg to dict: " + str(e), throttle_s = 5.0)
    return None
  for key in npdata_dict.keys():
    if npdata_dict[key] == -999:
      npdata_dict[key] = 0
  
  return npdata_dict


def convert_navposes_msg2dict(npsdata_msg):
  npsdata_dict = None
  for npdata_msg in npsdata_msg:
    try:
      npdata_dict = nepi_sdk.convert_msg2dict(npdata_msg)
      del npdata_dict['header']
      npsdata_dict[npdata_dict['name']] = npdata_dict
    except Exception as e:
      logger.log_warn("Failed to convert NavPose Data msg: " + str(e), throttle_s = 5.0)
  return npsdata_dict

def convert_navpose_amsl2wgs84(navpose_dict):
  if navpose_dict['frame_altitude'] == 'AMSL':
    geopoint_in = GeoPoint()
    geopoint_in.latitude = navpose_dict['latitude']
    geopoint_in.longitude = navpose_dict['longitude']
    geopoint_in.altitude = navpose_dict['altitude_m']
    geopoint_out = convert_amsl_to_wgs84(geopoint_in)
    navpose_dict['latitude'] = geopoint_out.latitude
    navpose_dict['longitude'] = geopoint_out.longitude
    navpose_dict['altitude_m'] = geopoint_out.altitude
    navpose_dict['frame_altitude'] = 'WGS84'
  return navpose_dict

def convert_navpose_wgs842amsl(navpose_dict):
  if navpose_dict['frame_altitude'] == 'WGS84':
    geopoint_in = GeoPoint()
    geopoint_in.latitude = navpose_dict['latitude']
    geopoint_in.longitude = navpose_dict['longitude']
    geopoint_in.altitude = navpose_dict['altitude_m']
    geopoint_out = convert_wgs84_to_amsl(geopoint_in)
    navpose_dict['latitude'] = geopoint_out.latitude
    navpose_dict['longitude'] = geopoint_out.longitude
    navpose_dict['altitude_m'] = geopoint_out.altitude
    navpose_dict['frame_altitude'] = 'AMSL'
  return navpose_dict


  
### NavPose roll_deg and pitch_deg are always REP-103 FLU body angles (roll
### about x forward, pitch about y left), whatever frame_nav says. Only yaw and
### position change between ENU and NED, so both converters below pass roll and
### pitch through unchanged. Each converter tags the dict's frame_nav with the
### frame it converted to. Linear velocity takes the position's transform; the
### roll and pitch rates pass through and the yaw rate changes sign.
def convert_navpose_enu2ned(navpose_dict):
  rpy_enu_d = [navpose_dict['roll_deg'], navpose_dict['pitch_deg'], navpose_dict['yaw_deg']]
  yaw_ned_d = convert_yaw_enu2ned(rpy_enu_d[2])
  rpy_ned_d = [rpy_enu_d[0],rpy_enu_d[1],yaw_ned_d]
  [navpose_dict['roll_deg'], navpose_dict['pitch_deg'], navpose_dict['yaw_deg']] = rpy_ned_d

  point_ned= [navpose_dict['y_m'], navpose_dict['x_m'], - navpose_dict['z_m']]
  [navpose_dict['x_m'], navpose_dict['y_m'], navpose_dict['z_m']] = point_ned

  if 'x_m_per_sec' in navpose_dict:
    vel_ned = [navpose_dict['y_m_per_sec'], navpose_dict['x_m_per_sec'], - navpose_dict['z_m_per_sec']]
    [navpose_dict['x_m_per_sec'], navpose_dict['y_m_per_sec'], navpose_dict['z_m_per_sec']] = vel_ned
  if 'yaw_deg_per_sec' in navpose_dict:
    navpose_dict['yaw_deg_per_sec'] = - navpose_dict['yaw_deg_per_sec']

  navpose_dict['frame_nav'] = 'NED'
  return navpose_dict

def convert_navpose_ned2enu(navpose_dict):
  rpy_ned_d = [navpose_dict['roll_deg'], navpose_dict['pitch_deg'], navpose_dict['yaw_deg']]
  yaw_enu_d = convert_yaw_ned2enu(rpy_ned_d[2])
  rpy_enu_d = [rpy_ned_d[0],rpy_ned_d[1],yaw_enu_d]
  [navpose_dict['roll_deg'], navpose_dict['pitch_deg'], navpose_dict['yaw_deg']] = rpy_enu_d

  point_enu = [navpose_dict['y_m'], navpose_dict['x_m'], - navpose_dict['z_m']]
  [navpose_dict['x_m'], navpose_dict['y_m'], navpose_dict['z_m']] = point_enu

  if 'x_m_per_sec' in navpose_dict:
    vel_enu = [navpose_dict['y_m_per_sec'], navpose_dict['x_m_per_sec'], - navpose_dict['z_m_per_sec']]
    [navpose_dict['x_m_per_sec'], navpose_dict['y_m_per_sec'], navpose_dict['z_m_per_sec']] = vel_enu
  if 'yaw_deg_per_sec' in navpose_dict:
    navpose_dict['yaw_deg_per_sec'] = - navpose_dict['yaw_deg_per_sec']

  navpose_dict['frame_nav'] = 'ENU'
  return navpose_dict




### The geoid height N (pygeodesy GeoidKarney) is the geoid's height above the
### WGS84 ellipsoid, so ellipsoid height th = AMSL + N and AMSL = th - N.
def convert_amsl_to_wgs84(geopoint_in):
  geoid_height = get_navpose_geoid_height_at_geopoint(geopoint_in)
  geopoint_out = GeoPoint()
  geopoint_out.latitude = geopoint_in.latitude
  geopoint_out.longitude = geopoint_in.longitude
  geopoint_out.altitude = geopoint_in.altitude + geoid_height
  return geopoint_out
  
def convert_wgs84_to_amsl(geopoint_in):
  geoid_height = get_navpose_geoid_height_at_geopoint(geopoint_in)
  geopoint_out = GeoPoint()
  geopoint_out.latitude = geopoint_in.latitude
  geopoint_out.longitude = geopoint_in.longitude
  geopoint_out.altitude = geopoint_in.altitude - geoid_height
  return geopoint_out



### Function to Convert Quaternion Attitude to Roll, Pitch, Yaw Degrees
def convert_quat2rpy(xyzw_attitude):
  rpy_attitude_rad = tf.transformations.euler_from_quaternion(xyzw_attitude)
  rpy_attitude_deg = np.array(rpy_attitude_rad) * 180/math.pi
  roll_deg = rpy_attitude_deg[0] 
  pitch_deg = rpy_attitude_deg[1] 
  yaw_deg = rpy_attitude_deg[2]
  return rpy_attitude_deg

### Function to Convert Roll, Pitch, Yaw Degrees to Quaternion Attitude
def convert_rpy2quat(rpy_attitude_deg):
  roll_rad = math.radians(rpy_attitude_deg[0])
  pitch_rad = math.radians(rpy_attitude_deg[1]) 
  yaw_rad = math.radians(rpy_attitude_deg[2])
  # Static xyz (sxyz), the same convention convert_quat2rpy reads back with
  # euler_from_quaternion's default. The "ryzx" (pitch, yaw, roll) form
  # agrees with it only when at most one angle is non-zero.
  xyzw_attitude = tf.transformations.quaternion_from_euler(roll_rad,pitch_rad,yaw_rad,axes="sxyz")
  #xyzw_attitude = tf.transformations.quaternion_from_euler(pitch_rad, yaw_rad, roll_rad, axes="ryzx")
  return xyzw_attitude




### Function to Convert Yaw NED to Yaw ENU
def convert_yaw_ned2enu(yaw_ned_deg):
  yaw_enu_deg = 90-yaw_ned_deg
  if yaw_enu_deg < -180:
    yaw_enu_deg = 360 + yaw_enu_deg
  elif yaw_enu_deg > 180:
    yaw_enu_deg = yaw_enu_deg - 360
  return yaw_enu_deg

### Function to Convert Yaw ENU to Yaw NED
def convert_yaw_enu2ned(yaw_enu_deg):
  yaw_ned_deg =  90-yaw_enu_deg
  if yaw_ned_deg < -180:
    yaw_ned_deg = 360 + yaw_ned_deg
  elif yaw_ned_deg > 180:
    yaw_ned_deg = yaw_ned_deg - 360
  return yaw_ned_deg


### Function to Convert Yaw from Body to ENU Frame
def convert_yaw_body2enu(yaw_body_deg,cur_heading_deg):
  # cur_heading_deg is a compass heading (0 = north, clockwise positive), whose
  # ENU yaw is 90 - heading. Body yaw is counter-clockwise positive, the same
  # sense as ENU yaw, so it adds. Heading 0, body yaw 0 gives 90 (north);
  # heading 90, body yaw 10 gives 10.
  cur_yaw_enu_deg = 90 - cur_heading_deg
  yaw_enu_deg =  cur_yaw_enu_deg + yaw_body_deg
  # Wrap to (-180, 180]
  yaw_enu_deg = float(yaw_enu_deg) % 360.0
  if yaw_enu_deg > 180.0:
    yaw_enu_deg = yaw_enu_deg - 360.0
  return yaw_enu_deg

### Function to Convert Point from Body to ENU Frame
def convert_point_body2enu(point_body_m,yaw_enu_deg):
  point_bearing_enu_deg = yaw_enu_deg + math.degrees(math.atan2(point_body_m[1],point_body_m[0]))
  point_bearing_enu_rad = math.radians(point_bearing_enu_deg)
  xy_body_m = math.sqrt(point_body_m[0]**2 + point_body_m[1]**2)
  x_enu_m = xy_body_m * math.cos(point_bearing_enu_rad)
  y_enu_m = xy_body_m * math.sin(point_bearing_enu_rad)
  point_enu_m = [x_enu_m,y_enu_m,point_body_m[2]]
  return point_enu_m
  
### Function to Convert from ENU Frame to Point from Body
def convert_point_enu2body(point_enu_m,yaw_enu_deg):
  # Inverse of convert_point_body2enu: rotate by -yaw.
  point_bearing_body_deg = math.degrees(math.atan2(point_enu_m[1],point_enu_m[0])) - yaw_enu_deg
  point_bearing_body_rad = math.radians(point_bearing_body_deg)
  xy_enu_m = math.sqrt(point_enu_m[0]**2 + point_enu_m[1]**2)
  x_body_m = xy_enu_m * math.cos(point_bearing_body_rad)
  y_body_m = xy_enu_m * math.sin(point_bearing_body_rad)
  point_body_m = [x_body_m,y_body_m,point_enu_m[2]]
  return point_body_m


### Function to Convert Yaw from Body to NED Frame
def convert_yaw_body2ned(yaw_body_deg,cur_heading_deg):
  cur_yaw_ned_deg = cur_heading_deg
  if cur_yaw_ned_deg > 180: # Convert to +-180
    cur_yaw_ned_deg = cur_yaw_ned_deg - 360
  yaw_ned_deg =  cur_yaw_ned_deg + yaw_body_deg
  return yaw_ned_deg

### Function to Convert Point from Body to NED Frame
def convert_point_body2ned(point_body_m,yaw_ned_deg):
  point_bearing_ned_deg = yaw_ned_deg - math.degrees(math.atan2(point_body_m[1],point_body_m[0]))
  point_bearing_ned_rad = math.radians(point_bearing_ned_deg)
  xy_body_m = math.sqrt(point_body_m[0]**2 + point_body_m[1]**2)
  x_ned_m = xy_body_m * math.cos(point_bearing_ned_rad)
  y_ned_m = xy_body_m * math.sin(point_bearing_ned_rad)
  point_ned_m = [x_ned_m,y_ned_m,-point_body_m[2]]
  return point_ned_m


def convert_transform_dict2msg(transform_dict):
  transform_dict = check_transform_dict(transform_dict)
  transform_msg = Transform()
  if transform_dict is not None:
    #logger.log_warn("Creating Transform Msg from Dict", data = [transform_dict], throttle_s = 5.0)
    try:

      transform_msg.x_m = transform_dict['x_m'] 
      transform_msg.y_m = transform_dict['y_m']
      transform_msg.z_m = transform_dict['z_m']

      transform_msg.x_invert = transform_dict['x_invert'] 
      transform_msg.y_invert = transform_dict['y_invert']
      transform_msg.z_invert = transform_dict['z_invert']

      transform_msg.roll_deg = transform_dict['roll_deg']
      transform_msg.pitch_deg = transform_dict['pitch_deg'] 
      transform_msg.yaw_deg = transform_dict['yaw_deg']

      transform_msg.roll_invert = transform_dict['roll_invert']
      transform_msg.pitch_invert = transform_dict['pitch_invert'] 
      transform_msg.yaw_invert = transform_dict['yaw_invert']


      transform_msg.heading_deg = transform_dict['heading_deg'] 
      transform_msg.heading_invert = transform_dict['heading_invert']


      transform_msg.x_m_offset = transform_dict.get('x_m_offset',0)
      transform_msg.y_m_offset = transform_dict.get('y_m_offset',0)
      transform_msg.z_m_offset = transform_dict.get('z_m_offset',0)
      transform_msg.roll_deg_offset = transform_dict.get('roll_deg_offset',0)
      transform_msg.pitch_deg_offset = transform_dict.get('pitch_deg_offset',0)
      transform_msg.yaw_deg_offset = transform_dict.get('yaw_deg_offset',0)
      transform_msg.heading_deg_offset = transform_dict.get('heading_deg_offset',0)

    except Exception as e:
      logger.log_warn("Failed to convert Transform Data dict: " + str(e), throttle_s = 5.0)
  return transform_msg



def convert_transform_dict2list(transform_dict):

    transform_list = copy.deepcopy(BLANK_TRANSFORM_LIST)
    try:
      transform_list[0] = transform_dict['x_m'] + transform_dict['x_m_offset']
      transform_list[1] = transform_dict['y_m'] + transform_dict['y_m_offset']
      transform_list[2] = transform_dict['z_m'] + transform_dict['z_m_offset']

      transform_list[3] = transform_dict['roll_deg'] + transform_dict['roll_deg_offset']
      transform_list[4] = transform_dict['pitch_deg'] + transform_dict['pitch_deg_offset']
      transform_list[5] = transform_dict['yaw_deg'] + transform_dict['yaw_deg_offset']
      transform_list[6] = transform_dict['heading_deg'] + transform_dict['heading_deg_offset']
    except Exception as e:
      logger.log_warn("Failed to convert Transform Data dict to list: " + str(e), throttle_s = 5.0)
    return transform_list

def convert_transform_msg2list(transform_msg):
  transform_list = copy.deepcopy(BLANK_TRANSFORM_LIST)
  try:
    msg_dict = nepi_sdk.convert_msg2dict(transform_msg)
    transform_list[0] = msg_dict['x_m'] + msg_dict['x_m_offset']
    transform_list[1] = msg_dict['y_m'] + msg_dict['y_m_offset']
    transform_list[2] = msg_dict['z_m'] + msg_dict['z_m_offset']

    transform_list[3] = msg_dict['roll_deg'] + msg_dict['roll_deg_offset']
    transform_list[4] = msg_dict['pitch_deg'] + msg_dict['pitch_deg_offset']
    transform_list[5] = msg_dict['yaw_deg'] + msg_dict['yaw_deg_offset']
    transform_list[6] = msg_dict['heading_deg'] + msg_dict['heading_deg_offset']
  
  except Exception as e:
    logger.log_warn("Failed to convert Transform Msg to list: " + str(e), throttle_s = 5.0)
  return transform_list