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

import copy
import math

import numpy as np

from nepi_sdk import nepi_utils
from nepi_sdk import nepi_sdk
from nepi_sdk import nepi_process
from nepi_sdk import nepi_controls
from nepi_sdk import nepi_nav
from nepi_sdk import nepi_img

from sensor_msgs.msg import Image

from geographic_msgs.msg import GeoPoint
from nepi_interfaces.msg import Target, Targets, TargetsStatus
from nepi_interfaces.msg import NavPose



logger = nepi_sdk.sdk_logger

TARGET_FRAME_OPTIONS = ['source','system','global']
TARGET_DISPLAY_TYPE_OPTIONS = ['crosshair','reticle', 'bbox', 'box']

BLANK_TARGET_DICT = {
    'timestamp': 0,
    'name': '',
    'class_name': '',
    'id': 0,
    'uid': '',
    'confidence': 1,

    'lock_frame': 'global',


    #####################
    # Target Info
    #####################

    ###################
    # Target Data Based On Source Data
    'area_ratio': 1,
    'volume_ratio': 1,

    #####################
    # Target Geometric Data
    'width_degs': 1,
    'height_degs': 1,

    # If Available
    'width_m': -999,
    'height_m': -999,
    'depth_m': -999,

    #####################
    # Target Frame Data provided in
    # source, system, and global frames.
    #####################

    ###################
    ## Source Frame Data ENU Reference Frame
    'source_yaw_deg': 0,
    'source_pitch_deg': 0,
    'source_range_m': -999,

    'source_yaw_deg_per_sec': -999,
    'source_pitch_deg_per_sec': -999,
    'source_range_m_per_sec': -999,

    ###################
    ## System Frame Data ENU Reference Frame
    'system_yaw_deg': 0,
    'system_pitch_deg': 0,
    'system_range_m': -999,

    'system_yaw_deg_per_sec': -999,
    'system_pitch_deg_per_sec': -999,
    'system_range_m_per_sec': -999,

    ###################
    ## Global Frame Data ENU Reference Frame
    'global_yaw_deg': 0,
    'global_pitch_deg': 0,
    'global_range_m': -999,

    'global_yaw_deg_per_sec': -999,
    'global_pitch_deg_per_sec': -999,
    'global_range_m_per_sec': -999,

    ###################
    ## Target NavPose Data ENU Reference Frame
    # Updated from sourcepose_msg
    # Updates based on target's set lock_frame option
    #####################
    
    'target_navpose_dict': copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT),


    #####################
    # Target Signature Data
    #####################

    # Color Distribution Percent 
    'color_black': 0,	
    'color_white': 0,	
    'color_red': 0,	
    'color_blue': 0,	
    'color_yellow': 0,	
    'color_cyan': 0,	
    'color_magenta': 0,	
    'color_green': 0,	

    # Shape Distribution Data in Percent
    'shape_triangle': 0,
    'shape_rectangle': 0,
    'shape_quadrilateral': 0,
    'shape_pentagon': 0,
    'shape_hexagon': 0,
    'shape_circle': 0,

    # Contour Data
    'contour_moments': [],

    # Intensity Data
    'intensity': 0,


    ######################
    # Target Display Data
    #######################
    'display_type': 'bbox',
    'display_name': 'target',
    'display_text': '',


    # Overlay Controls
    'display_size_ratio': 0.5,
    'display_thickness_ratio': 0.5,
    'display_text_ratio': 0.5,
    'display_transparency_ratio': 0,

    # Overlay Color
    'display_r': 0,
    'display_g': 255,
    'display_b': 0,

    # Rotation Degrees
    'display_rotate_deg': 0,

    'show_name': True,
    'show_frame': False,
    'show_pixel': False,
    'show_source': False,
    'show_system': False,
    'show_global': False,
    'show_text': False,

}
BLANK_PIXEL_BOX_DICT = {
    'xmin': 0,
    'ymin': 0,
    'xmax': 0,
    'ymax': 0
    }
    
BLANK_DETECT_DICT = {
    'name': '',
    'id': 0,
    'uid': '',
    'prob': 0,
    'xmin': 0,
    'ymin': 0,
    'xmax': 0,
    'ymax': 0
    }

def create_target_dict(target_dict = None, 
                       lock_frame = None,
                      pixel_box_dict = None,
                      detect_dict = None,
                    source_navpose_dict = None, 
                    transform_dict = None,
                    timestamp = None, 
                    cv2_img = None, 
                    cv2_img_status = None, 
                    np_depth_map = None,
                    np_intensity_map = None):

    target_dict = copy.deepcopy(target_dict)
    if target_dict is None:
        target_dict = copy.deepcopy(BLANK_TARGET_DICT)
    for key in BLANK_TARGET_DICT.keys():
        if key not in target_dict.keys():
            target_dict[key] = BLANK_TARGET_DICT[key]

    if source_navpose_dict is None:
        source_navpose_dict = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
    navpose = nepi_nav.get_navpose_from_dict(source_navpose_dict, transform_dict) 

    if cv2_img_status is not None:
        if timestamp is None:
            timestamp = cv2_img_status.get('timestamp',None)
        height = cv2_img_status.get('height_px',1)
        width = cv2_img_status.get('width_px',1)
        height_deg = cv2_img_status.get('height_deg',70)
        if height_deg <= 0:
            height_deg = 70
        width_deg = cv2_img_status.get('width_deg',100)
        if width_deg <= 0:
            width_deg = 100
        min_range_m = cv2_img_status.get('min_range_m_adj',0)
        max_range_m = cv2_img_status.get('max_range_m_adj',1)

        range_start_deg = cv2_img_status.get('range_start_deg',45)
        range_stop_deg = cv2_img_status.get('range_stop_deg',-45)
        range_offset_deg = cv2_img_status.get('range_offset_deg',0)

        perspective = cv2_img_status.get('perspective','pov')
        if perspective == '':
            perspective = 'pov'
        stabilize_rotate_deg = cv2_img_status.get('stabilize_rotate_deg',0)
        live_adjust_rotate_deg = cv2_img_status.get('live_adjust_rotate_deg',0)
        live_adjust_x_pixels = cv2_img_status.get('live_adjust_x_pixels',0)
        live_adjust_x_degs = cv2_img_status.get('live_adjust_x_degs',0)
        live_adjust_y_pixels = cv2_img_status.get('live_adjust_y_pixels',0)
        live_adjust_y_degs = cv2_img_status.get('live_adjust_y_degs',0)
    else:
        height = 1
        width = 1
        height_deg = 70
        width_deg = 100
        min_range_m = 0
        max_range_m = 1
        range_start_deg = 0
        range_stop_deg = 0
        range_offset_deg = 0
        perspective = 'pov'
        stabilize_rotate_deg = 0
        live_adjust_rotate_deg = 0
        live_adjust_x_pixels = 0
        live_adjust_x_degs = 0
        live_adjust_y_pixels = 0
        live_adjust_y_degs = 0

    if cv2_img is not None:
         [height,width] = cv2_img.shape[0:2]

    if np_depth_map is not None:
        if  np_depth_map.shape[0:2] != (height, width):
            np_depth_map = None

    if detect_dict is not None:
        pixel_box_dict = detect_dict

    ########################
    # Target Info
    ########################
    if detect_dict is not None:
        name = detect_dict.get('name',target_dict['name'])
        class_name = detect_dict.get('name',target_dict['class_name'])
    else:
        name = target_dict['name']
        class_name = target_dict['class_name']

    if name == '':
        name = 'target'
    target_dict['name'] = name

    if class_name == '':
        class_name = name
    target_dict['class_name'] = class_name


    display_name = target_dict['display_name']
    if display_name == '':
        display_name = name
    target_dict['display_name'] = display_name

    if pixel_box_dict is not None:
        target_dict['id'] = pixel_box_dict.get('id', target_dict['id'])
        target_dict['uid'] = pixel_box_dict.get('uid', target_dict['uid'])
        target_dict['confidence'] = pixel_box_dict.get('prob', target_dict['confidence'])

    if timestamp is None:
        if pixel_box_dict is not None:
            timestamp = pixel_box_dict.get('timestamp', target_dict['timestamp'])
        else:
            timestamp = target_dict['timestamp']
    if timestamp == 0:
        timestamp = nepi_utils.get_time()
    target_dict['timestamp'] = float(timestamp)

    if lock_frame is not None:
        target_dict['lock_frame'] = lock_frame
    if target_dict['lock_frame'] not in TARGET_FRAME_OPTIONS:
        target_dict['lock_frame'] = 'global'

    if pixel_box_dict is not None:
        xmin_pixel = pixel_box_dict['xmin'] 
        xmax_pixel = pixel_box_dict['xmax'] 
        ymin_pixel = pixel_box_dict['ymin'] 
        ymax_pixel = pixel_box_dict['ymax'] 

        #logger.log_warn("Got target horz and vert", data =  [source_yaw_deg,source_pitch_deg], throttle_s = 10)
    else:
        # The target's own source angles and extent stand; its pixel box,
        # clamped to the image below, is used only for image based data
        [xmin_pixel,xmax_pixel,ymin_pixel,ymax_pixel] = get_pixels_from_target_dict(target_dict, cv2_img, cv2_img_status)

    if xmin_pixel < 0:
        xmin_pixel = 0
    if xmax_pixel > width:
        xmax_pixel = width
    if ymin_pixel < 0:
        ymin_pixel = 0
    if ymax_pixel > height:
        ymax_pixel = height        

    x_pixel = float(xmin_pixel + ((xmax_pixel - xmin_pixel))  / 2)
    y_pixel = float(ymin_pixel + ((ymax_pixel - ymin_pixel))  / 2) 

    width_pixels = xmax_pixel - xmin_pixel
    if width_pixels <= 0:
        width_pixels = 1
    height_pixels = ymax_pixel - ymin_pixel
    if height_pixels <= 0:
        height_pixels = 1

    y_offset = ((y_pixel/height) - 0.5) * height
    x_offset = ((x_pixel/width) - 0.5) * width


    if pixel_box_dict is not None:
        source_pitch_deg = (y_offset/height * float(height_deg))  + live_adjust_y_degs
        source_yaw_deg = -1 * (x_offset/width * float(width_deg))  - live_adjust_x_degs

        width_degs = (width_pixels / width) * float(width_deg)
        height_degs = (height_pixels / height) * float(height_deg)        
    else:
        [source_yaw_deg,source_pitch_deg] = [target_dict['source_yaw_deg'],target_dict['source_pitch_deg']]
        [width_degs,height_degs] = [target_dict['width_degs'],target_dict['height_degs']]
    
    area_pixels = width_pixels * height_pixels
    if area_pixels > 1:
        area_ratio = area_pixels / (width * height)
    else:
        area_ratio = -999




    if perspective == 'pov' and pixel_box_dict is not None:
        img_rotate_deg = (stabilize_rotate_deg + live_adjust_rotate_deg)
        if img_rotate_deg != 0:
            try:
                [source_yaw_deg,source_pitch_deg] = nepi_utils.rotate_point(source_yaw_deg,source_pitch_deg, img_rotate_deg)
            except Exception as e:
                logger.log_warn("Failed to adjust rotation " + str(e), data =  [source_yaw_deg,source_pitch_deg,-1 *  img_rotate_deg], throttle_s = 10)



    source_range_m = -999
    ###########################
    # Needs Calculation if dat available
    width_m = -999
    height_m = -999
    depth_m = -999
    volume_ratio = -999
    ###########################
    if np_depth_map is not None and width >= 10 and height >=10:
        if perspective == 'pov':
            try:
                source_depth_m = nepi_img.get_range_from_npDepthMap(np_depth_map, xmin_pixel, xmax_pixel, ymin_pixel, ymax_pixel)
                source_range_m = nepi_nav.get_range_from_depth_enu(source_depth_m, source_pitch_deg, source_yaw_deg)
                # width_m = -999
                # height_m = -999
                # depth_m = -999       
                # volume_ratio = -999      
            except Exception as e:
                logger.log_debug("Failed to get target depth from np_depth_map: " + str(e))
        if perspective == 'range':
            xy_range = nepi_utils.point_distance(x_pixel,y_pixel)
            delta_range = max_range_m - min_range_m
            source_range_m = round(min_range_m + xy_range * delta_range, 3)



    target_intensity = -999
    if np_intensity_map is not None and width >= 10 and height >=10:
        if perspective == 'pov':
            pass
        if perspective == 'range':
            try:
                target_intensity = nepi_img.get_intensity_from_npIntensityMap(np_intensity_map, xmin_pixel, xmax_pixel, ymin_pixel, ymax_pixel)
            except Exception as e:
                logger.log_debug("Failed to get target intensity from np_intensity_map: " + str(e))



    #####################
    # Target Data
    #####################
  
    ###################
    # Target Relative Data Based On Source Data
    target_dict['area_ratio'] = area_ratio
    target_dict['volume_ratio'] = volume_ratio

    #####################
    # Target Geometric Data
    target_dict['width_degs'] = width_degs
    target_dict['height_degs'] = height_degs

    # If Available
    target_dict['width_m'] = width_m
    target_dict['height_m'] = height_m
    target_dict['depth_m'] = depth_m

   
    ###################
    ## Target NavPose Data ENU Reference Frame
    # Updated from source_navpose_msg
    # Updates based on target's set lock_frame option
    #####################

    target_navpose = copy.deepcopy(nepi_nav.BLANK_NAVPOSE)
    try:
        target_navpose['navpose_frame'] = name + '_frame'
        target_navpose['navpose_description'] = name
        target_navpose['frame_nav'] = navpose['frame_nav']
        target_navpose['frame_altitude'] = navpose['frame_altitude']
        target_navpose['frame_depth'] = navpose['frame_depth']
        target_navpose['geoid_height_meters'] = navpose['geoid_height_meters']

        # target_navpose['roll_deg'] = navpose['roll_deg']

        # #logger.log_warn("Calc target pitch from", data =  [navpose['pitch_deg'], source_pitch_deg], throttle_s = 10)
        # target_navpose['pitch_deg'] = navpose['pitch_deg'] + source_pitch_deg
        # #logger.log_warn("Calc target yaw from", data =  [navpose['yaw_deg'], source_yaw_deg], throttle_s = 10)
        # target_navpose['yaw_deg'] = navpose['yaw_deg'] + source_yaw_deg
        # # logger.log_warn("Calc target yaw pitch dict", data = [target_navpose['pitch_deg'], target_navpose['yaw_deg']] , throttle_s = 10)
        # target_navpose['heading_deg'] = 0 


        if int(float(navpose['latitude'])) == -999 or int(float(navpose['longitude'])) == -999:
            navpose['latitude'] = 0
            navpose['longitude'] = 0
        if int(float(navpose['altitude_m'])) == -999:
            navpose['altitude_m'] = 0
        if int(float(navpose['depth_m'])) == -999:
            navpose['depth_m'] = 0

        if source_range_m != -999:
            target_navpose['has_location'] = True
            target_navpose['has_altitude'] = True
            target_navpose['has_depth'] = True
            [x,y,z] = nepi_nav.get_xyz_from_rangebearings(source_range_m,source_yaw_deg,source_pitch_deg)
            cur_geopoint_geo = GeoPoint()
            cur_geopoint_geo.latitude = navpose['latitude']
            cur_geopoint_geo.longitude = navpose['longitude']
            cur_geopoint_geo.altitude = navpose['altitude_m']
            gp = nepi_nav.get_geopoint_at_enu_point(cur_geopoint_geo,[x,y,z])
            target_navpose['latitude'] = gp.latitude
            target_navpose['longitude'] = gp.longitude    
            target_navpose['altitude_m'] = gp.altitude         
            target_navpose['depth_m'] = navpose['depth_m'] + cur_geopoint_geo.altitude - gp.altitude 
        else:
            target_navpose['has_location'] = False
            target_navpose['has_altitude'] = False
            target_navpose['has_depth'] = False
            target_navpose['latitude'] = navpose['latitude']
            target_navpose['longitude'] = navpose['longitude']  
            target_navpose['altitude_m'] = navpose['altitude_m']  
            target_navpose['depth_m'] = navpose['depth_m']        

    except Exception as e:
        logger.log_warn("Failed process target navpose data: " + str(e), throttle_s = 5) 

    target_dict['target_navpose_dict'] = nepi_nav.transform_navpose_dict(target_navpose, None)
    #logger.log_warn("Got target yaw and pitch", data =  [width_pixels,height_pixels,x_pixel,y_pixel,x_offset,y_offset,source_yaw_deg,source_pitch_deg,img_rotate_deg,source_yaw_deg,source_pitch_deg], throttle_s = 10)


    ##################
    # Source Range and Bearings Data ENU Reference Frame
    #################
    target_dict['source_yaw_deg'] = source_yaw_deg
    target_dict['source_pitch_deg'] = source_pitch_deg
    target_dict['source_range_m'] = source_range_m


    ########################
    # System Range and Bearings Data ENU Reference Frame
    ########################

    #[source_pan_deg,source_tilt_deg] = get_source_pan_tilt_degs(source_navpose_dict, transform_dict)

    # target_dict['system_yaw_deg'] =  source_yaw_deg_adj + source_yaw_deg 
    # target_dict['system_pitch_deg'] =  source_tilt_deg + source_pitch_deg
    # target_dict['system_range_m'] = source_range_m


    ########################
    # Global Range and Bearings Data ENU Reference Frame
    ########################

    # target_dict['global_yaw_deg'] =  ['system_yaw_deg']
    # target_dict['global_pitch_deg'] =  target_dict['system_pitch_deg']
    # target_dict['global_range_m'] = source_range_m



    ########################
    # Target Signiture Data
    ########################
    # Starts all unset so a file source or a failed computation never publishes zeros 
    target_pixel_box_dict = {
        'xmin': xmin_pixel,
        'xmax': xmax_pixel,
        'ymin': ymin_pixel,
        'ymax': ymax_pixel
        }
    target_signature_dict = None
    if cv2_img is not None:
        try:
            target_signature_dict = nepi_img.get_target_signature(cv2_img, target_pixel_box_dict)
        except Exception as e:
            logger.log_debug("Failed to get target signature from cv2_img: " + str(e), throttle_s = 5)
    if target_signature_dict is None:
        target_signature_dict = nepi_img.get_target_signature(None, target_pixel_box_dict)


    if target_signature_dict is not None:
        try:
            # Color Distribution Percent
            target_dict['color_black'] = target_signature_dict['color_black']
            target_dict['color_white'] = target_signature_dict['color_white']
            target_dict['color_red'] = target_signature_dict['color_red']
            target_dict['color_blue'] = target_signature_dict['color_blue']
            target_dict['color_yellow'] = target_signature_dict['color_yellow']
            target_dict['color_cyan'] = target_signature_dict['color_cyan']
            target_dict['color_magenta'] = target_signature_dict['color_magenta']
            target_dict['color_green'] = target_signature_dict['color_green']

            # Shape Distribution Data in Percent
            target_dict['shape_triangle'] = target_signature_dict['shape_triangle']
            target_dict['shape_rectangle'] = target_signature_dict['shape_rectangle']
            target_dict['shape_quadrilateral'] = target_signature_dict['shape_quadrilateral']
            target_dict['shape_pentagon'] = target_signature_dict['shape_pentagon']
            target_dict['shape_hexagon'] = target_signature_dict['shape_hexagon']
            target_dict['shape_circle'] = target_signature_dict['shape_circle']

            # Contour Data
            target_dict['contour_moments'] = target_signature_dict['contour_moments']



        except Exception as e:
            logger.log_debug("Failed to get target signature from cv2_img: " + str(e), throttle_s = 5)

    target_dict['intensity'] = target_intensity




    return target_dict


   

def convert_target_dict2msg(target_dict = None):
    target_msg = Target()

    if target_dict is None:
        return None
    target_dict = copy.deepcopy(target_dict)

    for key in BLANK_TARGET_DICT.keys():
        if key not in target_dict.keys():
            target_dict[key] = BLANK_TARGET_DICT[key]


    target_msg.timestamp = target_dict['timestamp']
    target_msg.name = target_dict['name']
    target_msg.class_name = target_dict['class_name']
    target_msg.id = target_dict['id']
    target_msg.uid = target_dict['uid']
    target_msg.confidence = target_dict['confidence']
    target_msg.lock_frame = target_dict['lock_frame']




   ###################
    # Target Relative Data Based On Source Data
    target_msg.area_ratio = target_dict['area_ratio']
    target_msg.volume_ratio = target_dict['volume_ratio']

    #####################
    # Target Geometric Data
    target_msg.width_degs = target_dict['width_degs']
    target_msg.height_degs = target_dict['height_degs']

    # If Available
    target_msg.width_m = target_dict['width_m']
    target_msg.height_m = target_dict['height_m']
    target_msg.depth_m = target_dict['depth_m']


    ###################
    ## Target NavPose Data ENU Reference Frame
    # Updated from source_navpose_msg
    # Updates based on target's set lock_frame option
    #####################
    target_msg.target_navpose_msg = nepi_nav.convert_navpose_dict2msg(target_dict['target_navpose_dict'])



    #####################
    # Target Frame Data provided in
    # source, system, and global frames.
    #####################

    ###################
    ## Source NavPose Data ENU Reference Frame
    target_msg.source_yaw_deg = target_dict['source_yaw_deg']
    target_msg.source_pitch_deg = target_dict['source_pitch_deg']
    target_msg.source_range_m = target_dict['source_range_m']

    target_msg.source_yaw_deg_per_sec = target_dict['source_yaw_deg_per_sec']
    target_msg.source_pitch_deg_per_sec = target_dict['source_pitch_deg_per_sec']
    target_msg.source_range_m_per_sec = target_dict['source_range_m_per_sec']

    ###################
    ## System NavPose Data ENU Reference Frame
    target_msg.system_yaw_deg = target_dict['system_yaw_deg']
    target_msg.system_pitch_deg = target_dict['system_pitch_deg']
    target_msg.system_range_m = target_dict['system_range_m']

    target_msg.system_yaw_deg_per_sec = target_dict['system_yaw_deg_per_sec']
    target_msg.system_pitch_deg_per_sec = target_dict['system_pitch_deg_per_sec']
    target_msg.system_range_m_per_sec = target_dict['system_range_m_per_sec']

    ###################
    ## Global NavPose Data ENU Reference Frame
    target_msg.global_yaw_deg = target_dict['global_yaw_deg']
    target_msg.global_pitch_deg = target_dict['global_pitch_deg']
    target_msg.global_range_m = target_dict['global_range_m']

    target_msg.global_yaw_deg_per_sec = target_dict['global_yaw_deg_per_sec']
    target_msg.global_pitch_deg_per_sec = target_dict['global_pitch_deg_per_sec']
    target_msg.global_range_m_per_sec = target_dict['global_range_m_per_sec']
 



    #####################
    # Target Signature Data
    #####################


    # Color Distribution Percent
    target_msg.color_black = target_dict['color_black']
    target_msg.color_white = target_dict['color_white']
    target_msg.color_red = target_dict['color_red']
    target_msg.color_blue = target_dict['color_blue']
    target_msg.color_yellow = target_dict['color_yellow']
    target_msg.color_cyan = target_dict['color_cyan']
    target_msg.color_magenta = target_dict['color_magenta']
    target_msg.color_green = target_dict['color_green']

    # Shape Distribution Data in Percent
    target_msg.shape_triangle = target_dict['shape_triangle']
    target_msg.shape_rectangle = target_dict['shape_rectangle']
    target_msg.shape_quadrilateral = target_dict['shape_quadrilateral']
    target_msg.shape_pentagon = target_dict['shape_pentagon']
    target_msg.shape_hexagon = target_dict['shape_hexagon']
    target_msg.shape_circle = target_dict['shape_circle']

    # Contour Data
    target_msg.contour_moments = target_dict['contour_moments']

    # Intensity Data
    target_msg.intensity = target_dict['intensity']

 
    ######################
    # Target Display Data
    #######################
    target_msg.display_type = target_dict['display_type']
    target_msg.display_name = target_dict['display_name']
    target_msg.display_text = target_dict['display_text']

    target_msg.display_size_ratio = target_dict['display_size_ratio']
    target_msg.display_thickness_ratio = target_dict['display_thickness_ratio']
    target_msg.display_text_ratio = target_dict['display_text_ratio']
    target_msg.display_transparency_ratio = target_dict['display_transparency_ratio']

    # Overlay Color
    target_msg.display_r = target_dict['display_r']
    target_msg.display_g = target_dict['display_g']
    target_msg.display_b = target_dict['display_b']

    # Rotation Degrees
    target_msg.display_rotate_deg = target_dict['display_rotate_deg']

    target_msg.show_name = target_dict['show_name']
    target_msg.show_frame = target_dict['show_frame']
    target_msg.show_pixel = target_dict['show_pixel']
    target_msg.show_source = target_dict['show_source']
    target_msg.show_system = target_dict['show_system']
    target_msg.show_global = target_dict['show_global']
    target_msg.show_text = target_dict['show_text']
    return target_msg



def create_targets_msg(targets_msg_list, 
                       source_navpose_msg = None, 
                       process_name = 'process',
                       process_namespace = 'unknown',
                       process_timestamp = None,
                       source_topic = '',
                       source_timestamp = None,
                       timestamp = None,
                        ):

    targets_msg = Targets()
    targets_msg.data_header.process_name = process_name
    targets_msg.data_header.process_namespace = process_namespace
    if process_timestamp is None:
        process_timestamp = nepi_utils.get_time()
    targets_msg.data_header.process_timestamp = float(process_timestamp)

    targets_msg.data_header.source_topic = source_topic
    if source_timestamp is None:
        source_timestamp = nepi_utils.get_time()
    targets_msg.data_header.source_timestamp = float(source_timestamp)

    if timestamp is None:
        timestamp = nepi_utils.get_time()            
    targets_msg.timestamp = float(timestamp)
    if source_navpose_msg is None:
        source_navpose_msg = NavPose()
    targets_msg.source_navpose_msg = source_navpose_msg
    targets_msg.num_targets = len(targets_msg_list)
    targets_msg.targets = targets_msg_list
    return targets_msg

def create_targets_status_msg( process_status_msg = None,
                              available_lock_frames = TARGET_FRAME_OPTIONS,
                              available_display_types = TARGET_DISPLAY_TYPE_OPTIONS,
                              available_classes = [],
                              selected_classes = [],
                              threshold_filter = 0.3
                             ):
    targeting_status_msg = TargetsStatus()
    if process_status_msg is not None:
        targeting_status_msg.process_status = process_status_msg
    targeting_status_msg.lock_frame_options = available_lock_frames
    targeting_status_msg.display_type_options = available_display_types
    targeting_status_msg.available_classes = sorted(available_classes)
    targeting_status_msg.selected_classes = sorted(selected_classes)
    targeting_status_msg.threshold_filter = threshold_filter
    return targeting_status_msg

def get_source_pan_tilt_degs(source_navpose_dict, transform_dict = None):
    """Source pan and tilt in the system frame: system angle = source angle + these.

    Args:
        source_navpose_dict (dict): NavPose dict of the image source.
        transform_dict (dict, optional): Extra transform applied to the source navpose. Defaults to None.

    Returns:
        list: [source_pan_deg, source_tilt_deg].
    """
    navpose = nepi_nav.get_navpose_from_dict(source_navpose_dict, transform_dict) 
    source_pan_deg = navpose['yaw_deg'] - source_navpose_dict['yaw_deg']
    if source_navpose_dict['has_pan_tilt'] == False:
        source_tilt_deg = source_navpose_dict['transform']['pitch_deg']
    else:
        source_tilt_deg = source_navpose_dict['tilt_deg'] + source_navpose_dict['pt_transform']['pitch_deg']
    return [source_pan_deg,source_tilt_deg]


def update_target_dict(target_dict = None, 
                    source_navpose_dict = None, 
                    transform_dict = None, 
                    timestamp = None, 
                    cv2_img = None, 
                    cv2_img_status = None, 
                    np_depth_map = None,
                    np_intensity_map = None):
    """Recompute a target's data from its lock frame angles on a new image.

    The lock frame angles stay as they are. The source angles are solved from
    them with the source navpose, then every other frame and the image based
    data are recomputed by create_target_dict.

    Args:
        target_dict (dict): Target to update (nepi_targets.BLANK_TARGET_DICT keys).
        source_navpose_dict (dict, optional): NavPose dict of the image source. Defaults to None.
        transform_dict (dict, optional): Extra transform applied to the source navpose. Defaults to None.
        timestamp (float, optional): Image time. Defaults to None.
        cv2_img (ndarray, optional): Image, for the target signature. Defaults to None.
        cv2_img_status (dict, optional): Image geometry dict (width_px, height_px, width_deg, height_deg, ...). Defaults to None.
        np_depth_map (ndarray, optional): Depth map in mm, for range. Defaults to None.
        np_intensity_map (ndarray, optional): Intensity map. Defaults to None.

    Returns:
        dict: The updated target dict.
    """
    target_dict = copy.deepcopy(target_dict)
    for key in BLANK_TARGET_DICT.keys():
        if key not in target_dict.keys():
            target_dict[key] = BLANK_TARGET_DICT[key]
    lock_frame = target_dict['lock_frame']
    if lock_frame not in TARGET_FRAME_OPTIONS:
        lock_frame = 'global'
        target_dict['lock_frame'] = lock_frame

    if source_navpose_dict is None:
        source_navpose_dict = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)

    [lock_yaw_deg,lock_pitch_deg] = [target_dict[lock_frame + '_yaw_deg'],target_dict[lock_frame + '_pitch_deg']]
    # if lock_frame != 'source':
    #     # Inverse of the system frame in create_target_dict. The global frame equals the system frame.
    #     # [source_pan_deg,source_tilt_deg] = get_source_pan_tilt_degs(source_navpose_dict, transform_dict)
    #     if source_navpose_dict.get('has_pan_tilt', False) == True:
    #         roll_deg = source_navpose_dict.get('roll_deg',0)
    #         pitch_deg = source_navpose_dict.get('pitch_deg',0)
    #         yaw_deg = source_navpose_dict.get('pan_tilt_yaw_deg',0) - source_navpose_dict.get('yaw_deg',0)
    #         # transform = source_navpose_dict.get('transform',nepi_nav.BLANK_TRANFORM_DICT)
    #         # pt_transform = source_navpose_dict.get('pt_transform',nepi_nav.BLANK_TRANFORM_DICT)
    #         # pan_deg = source_navpose_dict.get('pan_deg',0) + transform('yaw_deg') + pt_transform('yaw_deg')
            
    #         [ar,ap,ayw]  = nepi_utils.rotate_angles([roll_deg, -1 * pitch_deg, 0 ],-1 * yaw_deg,'z')
    #         source_yaw_deg = lock_yaw_deg - yaw_deg
    #         source_pitch_deg = lock_pitch_deg - ap
    #     else:
    #         source_yaw_deg = lock_yaw_deg - navpose_dict.get('yaw_deg',0) 
    #         source_pitch_deg = lock_pitch_deg - navpose_dict.get('pitch_deg',0)
        
    #     target_dict['source_yaw_deg'] = source_yaw_deg
    #     target_dict['source_pitch_deg'] = source_tilt_deg

        
    #logger.log_warn("updated target dict: ", data=target_dict, throttle_s = 10)

    target_dict = create_target_dict(target_dict = target_dict, 
                    source_navpose_dict = source_navpose_dict,
                    transform_dict = transform_dict,
                    timestamp = timestamp,
                    cv2_img = cv2_img,
                    cv2_img_status = cv2_img_status,
                    np_depth_map = np_depth_map,
                    np_intensity_map = np_intensity_map
                    )

    [target_dict[lock_frame + '_yaw_deg'],target_dict[lock_frame + '_pitch_deg']] = [lock_yaw_deg,lock_pitch_deg]
    #logger.log_warn("returning target dict: ", data=target_dict, throttle_s = 10)


    return target_dict


def get_pixels_from_target_dict(target_dict, cv2_img = None, cv2_img_status = None):
    if cv2_img_status is not None:
        height = cv2_img_status.get('height_px',1)
        width = cv2_img_status.get('width_px',1)
        height_deg = cv2_img_status.get('height_deg',70)
        if height_deg <= 0:
            height_deg = 70
        width_deg = cv2_img_status.get('width_deg',100)
        if width_deg <= 0:
            width_deg = 100

        perspective = cv2_img_status.get('perspective','pov')
        if perspective == '':
            perspective = 'pov'
        stabilize_rotate_deg = cv2_img_status.get('stabilize_rotate_deg',0)
        live_adjust_rotate_deg = cv2_img_status.get('live_adjust_rotate_deg',0)
        live_adjust_x_degs = cv2_img_status.get('live_adjust_x_degs',0)
        live_adjust_y_degs = cv2_img_status.get('live_adjust_y_degs',0)
    else:
        height = 1
        width = 1
        height_deg = 70
        width_deg = 100

        perspective = 'pov'
        stabilize_rotate_deg = 0
        live_adjust_rotate_deg = 0
        live_adjust_x_degs = 0
        live_adjust_y_degs = 0

    if cv2_img is not None:
         [height,width] = cv2_img.shape[0:2]

    # Inverse of the pixel to source degrees mapping in create_target_dict
    [source_yaw_deg,source_pitch_deg] = [target_dict['source_yaw_deg'],target_dict['source_pitch_deg']]
    if perspective == 'pov':
        img_rotate_deg = (stabilize_rotate_deg + live_adjust_rotate_deg)
        if img_rotate_deg != 0:
            [source_yaw_deg,source_pitch_deg] = nepi_utils.rotate_point(source_yaw_deg,source_pitch_deg, -1 * img_rotate_deg)
    x_pixel = int( (width/2) - ((source_yaw_deg + live_adjust_x_degs) / width_deg) * width)
    y_pixel = int( (height/2) + ((source_pitch_deg - live_adjust_y_degs) / height_deg) * height)

    [width_degs,height_degs] = [target_dict['width_degs'],target_dict['height_degs']]
    width_pixels = int((width_degs / width_deg) * width)
    height_pixels = int((height_degs / height_deg) * height)

    xmin_pixel = int(x_pixel - width_pixels/2)
    xmax_pixel = int(x_pixel + width_pixels/2)
    ymin_pixel = int(y_pixel - height_pixels/2)
    ymax_pixel = int(y_pixel + height_pixels/2)

    return xmin_pixel,xmax_pixel,ymin_pixel,ymax_pixel



#######################################################
# Target Image Overlay Functions
#######################################################



BLANK_TARGET_OVERLAY_DICT = {
'name': 'target',

######################
# Target Frame Data
#######################
'lock_frame': 'source',
'yaw_deg': 0,
'pitch_deg': 0,
'range_m': -999,

######################
# Target Display Data
#######################
'display_type': 'bbox',
'display_name': 'target',
'display_text': '',

# Overlay Color
'display_r': 0,
'display_g': 255,
'display_b': 0,

# Rotation Degrees
'display_rotate_deg': 0,

'show_name': True,
'show_frame': False,
'show_source': False,
'show_system': False,
'show_global': False,
'show_text': False,

}