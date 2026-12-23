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

from nepi_interfaces.msg import Track
from nepi_interfaces.msg import NavPose
from nepi_interfaces.msg import ImageStatus


logger = nepi_sdk.sdk_logger


########################
## Process Utility Functions


BEST_FILTER_OPTIONS = ['SMALLEST','LARGEST']

# Target lock cue weights, see get_lock_match_score
LOCK_SIGNATURE_WEIGHT = 0.5
LOCK_POSITION_WEIGHT = 0.3
LOCK_SIZE_WEIGHT = 0.2
LOCK_RANGE_WEIGHT = 0.2
# A target may move one box diagonal in this time and still keep some position score
LOCK_MOVE_TIME_S = 0.5
# Smallest allowed move, about one pixel of a typical camera, for a lock with no size
LOCK_MIN_MOVE_DEG = 0.1

BASE_RESULTS_DICT = nepi_sdk.convert_msg2dict(Track())

def get_blank_results_dict():
  results_dict = copy.deepcopy(BASE_RESULTS_DICT)
  results_dict['timestamp'] = 0
  results_dict['age_sec'] = 0
  return results_dict

def filter_by_classes(targets_dict_list, class_filter_list):
    #print(targets_dict_list)


    filtered_targets = []
    if class_filter_list is None:
        class_filter_list = []
    if len(class_filter_list) == 0:
        filtered_targets = copy.deepcopy(targets_dict_list)
    else:
        for name in class_filter_list:
            for target_dict in targets_dict_list:
                if target_dict['name'] == name:
                    filtered_targets.append(target_dict)
                    #logger.log_info("Added target with name: " + str(name))

        # for target_dict in filtered_targets:   
        #     logger.log_info("Returning target with name: " + str(name))
    return filtered_targets
    


def filter_by_area(targets_dict_list, size_min_filter = .01, size_max_filter = .99):
    #print(targets_dict_list)

    filtered_targets = []

    for target_dict in targets_dict_list:
        target_area = target_dict['area_ratio']
        if target_area >= size_min_filter and target_area <= size_max_filter:
            filtered_targets.append(target_dict)
    #logger.log_info("Got Area filtered_targets: " + str(filtered_targets))
    return filtered_targets



# def filter_by_range(self,targets_dict_list, size_min_filter = .01, size_max_filter = .99):
#     ################
#     # Filter by min max range and angles
#     filtered_dict_list = []
#     cur_position = copy.deepcopy(self.current_position)
#     if cur_position is not None:
#       [cur_pan,cur_tilt] = [cur_position[0],cur_position[1]]
#       range_min = self.track_range_min_m
#       range_max = self.track_range_max_m
#       pan_min = self.track_pan_min_deg
#       pan_max = self.track_pan_max_deg
#       tilt_min = self.track_tilt_min_deg
#       tilt_max = self.track_tilt_max_deg

#       for target_dict in targets_dict_list:
#           target_valid = True
#           range_m = target_dict['range_m']
#           if (range_m < range_min or range_m > range_max) and range_m != -999:
#             target_valid = False
#           target_pan_angle = target_dict['azimuth_deg']
#           pan_angle =  cur_pan + target_pan_angle
#           if (pan_angle < pan_min or pan_angle > pan_max) and target_pan_angle != -999:
#             target_valid = False
#           target_tilt_angle = cur_pan + target_dict['elevation_deg']
#           tilt_angle =  cur_tilt + target_tilt_angle
#           if (tilt_angle < tilt_min or tilt_angle > tilt_max) and target_tilt_angle != -999:
#             target_valid = False
#           if target_valid == True:
#             filtered_dict_list.append(target_dict)
#           #logger.log_warn("Range Angle Filter returned: " + str(target_dict['target_name']) + " : " + str(target_valid) )
#           #logger.log_warn(str([range_m,cur_pan,cur_tilt]))
#           #logger.log_warn(str([range_m,target_pan_angle,target_tilt_angle]))
#           #logger.log_warn(str([range_m,pan_angle,tilt_angle]))
#     return filtered_dict_list

# def filter_by_bearings(self,targets_dict_list):
#     ################
#     # Filter by min max range and angles
#     filtered_dict_list = []
#     cur_position = copy.deepcopy(self.current_position)
#     if cur_position is not None:
#       [cur_pan,cur_tilt] = [cur_position[0],cur_position[1]]
#       range_min = self.track_range_min_m
#       range_max = self.track_range_max_m
#       pan_min = self.track_pan_min_deg
#       pan_max = self.track_pan_max_deg
#       tilt_min = self.track_tilt_min_deg
#       tilt_max = self.track_tilt_max_deg

#       for target_dict in targets_dict_list:
#           target_valid = True
#           range_m = target_dict['range_m']
#           if (range_m < range_min or range_m > range_max) and range_m != -999:
#             target_valid = False
#           target_pan_angle = target_dict['azimuth_deg']
#           pan_angle =  cur_pan + target_pan_angle
#           if (pan_angle < pan_min or pan_angle > pan_max) and target_pan_angle != -999:
#             target_valid = False
#           target_tilt_angle = cur_pan + target_dict['elevation_deg']
#           tilt_angle =  cur_tilt + target_tilt_angle
#           if (tilt_angle < tilt_min or tilt_angle > tilt_max) and target_tilt_angle != -999:
#             target_valid = False
#           if target_valid == True:
#             filtered_dict_list.append(target_dict)
#           #logger.log_warn("Range Angle Filter returned: " + str(target_dict['target_name']) + " : " + str(target_valid) )
#           #logger.log_warn(str([range_m,cur_pan,cur_tilt]))
#           #logger.log_warn(str([range_m,target_pan_angle,target_tilt_angle]))
#           #logger.log_warn(str([range_m,pan_angle,tilt_angle]))
#     return filtered_dict_list


def filter_by_threshold(targets_dict_list, threshold_filter):
    #print(targets_dict_list)

    filtered_targets = []

    for target_dict in targets_dict_list:
        prob = target_dict['confidence']
        if prob >= threshold_filter:
            filtered_targets.append(target_dict)
    #logger.log_info("Got Area filtered_targets: " + str(filtered_targets))
    return filtered_targets

def find_best(targets_dict_list, best_filter = 'LARGEST'):
    #print(tracks_dict_list)
    best_target = None
    for target_dict in targets_dict_list:
        
        best = True

        if best_target is not None:
            bsize = best_target['area_ratio']
            tsize = target_dict['area_ratio']
            bprob = best_target['confidence']
            tprob = target_dict['confidence']
            if best_filter == 'LARGEST' and tsize < bsize:
                best = False
            elif best_filter == 'SMALLEST' and tsize > bsize:
                best = False
            elif best_filter == 'PROPABILITY' and tprob < bprob:
                best = False

        if best == True:
            best_target = target_dict
    #logger.log_info("Got filtered_dict " + str(filtered_track))
    return best_target


def getBoxCenter(target_dict):
    # Source frame angles, deg: yaw positive left, pitch positive down
    return [target_dict['source_yaw_deg'], target_dict['source_pitch_deg']]

def getBoxSize(target_dict):
    # Source frame extent, deg
    width = max(target_dict['width_degs'], 0)
    height = max(target_dict['height_degs'], 0)
    return [width, height]

def getTargetTime(target_dict, default_time):
    # Unset timestamps are -999
    timestamp = target_dict.get('timestamp', -999)
    if timestamp is None or timestamp <= 0:
        timestamp = default_time
    return timestamp

def getLockVelocity(lock_dict, track_dict, lock_vel_degs):
    lock_time = getTargetTime(lock_dict, 0)
    track_time = getTargetTime(track_dict, 0)
    if lock_time > 0 and track_time > lock_time:
        delta_time = track_time - lock_time
        [lock_x, lock_y] = getBoxCenter(lock_dict)
        [track_x, track_y] = getBoxCenter(track_dict)
        # Averaged with the last estimate because box edges jitter a few pixels every frame
        lock_vel_degs = [0.5 * (lock_vel_degs[0] + (track_x - lock_x) / delta_time),
                         0.5 * (lock_vel_degs[1] + (track_y - lock_y) / delta_time)]
    return lock_vel_degs


def get_lock_match_score(lock_dict, target_dict, lock_vel_degs = (0.0, 0.0),
                         signature_weight = LOCK_SIGNATURE_WEIGHT, position_weight = LOCK_POSITION_WEIGHT,
                         size_weight = LOCK_SIZE_WEIGHT, range_weight = LOCK_RANGE_WEIGHT):
    """ Score how likely a target is the locked target seen again

    A weighted average of up to four cues, each 0.0 to 1.0, over the cues set on
    both sides. Position and size come from the targets' source frame angles
    (source_yaw_deg, source_pitch_deg, width_degs, height_degs).
    signature = nepi_img.get_target_match_score (color, shape, contour moments),
    position = 1 - (distance from the lock's predicted box center) / (allowed move),
    floored at 0. The prediction moves the lock center by lock_vel_degs over the
    time between the two timestamps. The allowed move is the lock box diagonal,
    at least LOCK_MIN_MOVE_DEG, stretched in proportion to that time once it
    passes LOCK_MOVE_TIME_S.
    size = smaller box area / larger box area,
    range = smaller source_range_m / larger source_range_m, only when both are set.

    Args:
        lock_dict (dict): The locked target, a Target msg as converted with
            nepi_sdk.convert_msg2dict
        target_dict (dict): A candidate target in the same form
        lock_vel_degs (list): Lock box center velocity [yaw, pitch] in source frame deg per second
        signature_weight (float): Weight of the signature cue
        position_weight (float): Weight of the position cue
        size_weight (float): Weight of the size cue
        range_weight (float): Weight of the range cue

    Returns:
        match_score (float): 0.0 (not the lock) to 1.0 (same place, size and look),
            or -999 if no cue is set on both sides
    """
    weighted_score = 0.0
    total_weight = 0.0

    if signature_weight > 0:
        signature_score = nepi_img.get_target_match_score(lock_dict, target_dict)
        if signature_score != -999:
            weighted_score += signature_weight * signature_score
            total_weight += signature_weight

    [lock_width, lock_height] = getBoxSize(lock_dict)
    [target_width, target_height] = getBoxSize(target_dict)

    if position_weight > 0:
        lock_time = getTargetTime(lock_dict, 0)
        target_time = getTargetTime(target_dict, 0)
        delta_time = 0.0
        if lock_time > 0 and target_time > lock_time:
            delta_time = target_time - lock_time
        [lock_x, lock_y] = getBoxCenter(lock_dict)
        [target_x, target_y] = getBoxCenter(target_dict)
        distance = math.hypot(target_x - (lock_x + lock_vel_degs[0] * delta_time),
                              target_y - (lock_y + lock_vel_degs[1] * delta_time))
        allowed_move = max(math.hypot(lock_width, lock_height), LOCK_MIN_MOVE_DEG) * max(1.0, delta_time / LOCK_MOVE_TIME_S)
        weighted_score += position_weight * max(0.0, 1.0 - distance / allowed_move)
        total_weight += position_weight

    if size_weight > 0:
        lock_area = lock_width * lock_height
        target_area = target_width * target_height
        if lock_area > 0 and target_area > 0:
            weighted_score += size_weight * min(lock_area, target_area) / float(max(lock_area, target_area))
            total_weight += size_weight

    if range_weight > 0:
        lock_range = lock_dict.get('source_range_m', -999)
        target_range = target_dict.get('source_range_m', -999)
        if lock_range > 0 and target_range > 0:
            weighted_score += range_weight * min(lock_range, target_range) / float(max(lock_range, target_range))
            total_weight += range_weight

    if total_weight > 0:
        return float(weighted_score / total_weight)
    return float(-999)


def find_lock_match(targets_dict_list, lock_dict, min_score = 0.7, lock_vel_degs = (0.0, 0.0),
                    signature_weight = LOCK_SIGNATURE_WEIGHT, position_weight = LOCK_POSITION_WEIGHT,
                    size_weight = LOCK_SIZE_WEIGHT, range_weight = LOCK_RANGE_WEIGHT):
    """ Find the target that best matches the locked target

    Scores every target with get_lock_match_score and keeps the highest one that
    reaches min_score.

    Args:
        targets_dict_list (list): Candidate target dicts
        lock_dict (dict): The locked target
        min_score (float): Lowest score accepted as the locked target
        lock_vel_degs (list): Lock box center velocity [yaw, pitch] in source frame deg per second
        signature_weight (float): Weight of the signature cue
        position_weight (float): Weight of the position cue
        size_weight (float): Weight of the size cue
        range_weight (float): Weight of the range cue

    Returns:
        [match_dict, match_score]: The best target and its score, or [None, -999]
            if no target reaches min_score
    """
    match_dict = None
    match_score = -999
    if lock_dict is not None and targets_dict_list is not None:
        for target_dict in targets_dict_list:
            score = get_lock_match_score(lock_dict, target_dict, lock_vel_degs = lock_vel_degs,
                                         signature_weight = signature_weight, position_weight = position_weight,
                                         size_weight = size_weight, range_weight = range_weight)
            if score != -999 and score >= min_score and score > match_score:
                match_dict = target_dict
                match_score = score
    return [match_dict, match_score]

