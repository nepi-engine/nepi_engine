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

import os
import numpy as np
import math
import time
import sys
import tf
import yaml
import threading
import copy



from nepi_sdk import nepi_sdk
from nepi_sdk import nepi_utils
from nepi_sdk import nepi_system
from nepi_sdk import nepi_nav

from std_msgs.msg import Empty, Int8, UInt8, UInt32, Int32, Bool, String, Float32, Float64

from geographic_msgs.msg import GeoPoint
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import Point, Pose, Quaternion
from nav_msgs.msg import Odometry

from nepi_interfaces.msg import MgrNavPoseStatus, NavPoseComponent, NavPoseSolution, MgrSystemStatus


from nepi_interfaces.msg import UpdateString, UpdateFloat, UpdateFloats, UpdateBool, UpdateInt, UpdateNavPose, UpdateTransform
from nepi_interfaces.msg import NavPose, NavPoses, NavPoseStatus, NavPosesStatus


from nepi_interfaces.srv import MgrNavPoseCapabilitiesQuery, MgrNavPoseCapabilitiesQueryRequest, MgrNavPoseCapabilitiesQueryResponse
from nepi_interfaces.srv import NavPosesQuery, NavPosesQueryRequest, NavPosesQueryResponse


from nepi_interfaces.msg import Transform
#from nepi_interfaces.srv import TransformsRegister, TransformsRegisterRequest, TransformsRegisterResponse
#from nepi_interfaces.srv import TransformsDelete, TransformsDeleteRequest, TransformsDeleteResponse

from nepi_api.node_if import NodePublishersIF, NodeClassIF
from nepi_api.messages_if import MsgIF
from nepi_api.system_if import SaveDataIF



#########################################
# Node Class
#########################################


class NavPoseMgr(object):
    MGR_NODE_NAME = 'navpose_mgr'
    
    NAVPOSE_BASE_FRAME = 'base_frame'
    NAVPOSE_BASE_FRAME_DESC = 'NEPI base navpose frame'

    NAVPOSE_NAV_FRAME_OPTIONS = nepi_nav.NAVPOSE_NAV_FRAME_OPTIONS 
    NAVPOSE_ALT_FRAME_OPTIONS = nepi_nav.NAVPOSE_ALT_FRAME_OPTIONS
    NAVPOSE_DEPTH_FRAME_OPTIONS = nepi_nav.NAVPOSE_DEPTH_FRAME_OPTIONS

    MIN_PUB_RATE = 1.0
    MAX_PUB_RATE = 30.0

    FACTORY_NAV_FRAME = 'ENU'
    FACTORY_ALT_FRAME = 'WGS84'



    NAVPOSE_COMPONENT_NAMES = ['navpose_init','navpose_update','navpose_offset','navpose_reset']
    NAVPOSE_COMPONENT_TOPICS = ['init_topic','update_topic','offset_topic','reset_topic']
    
    ZERO_TRANSFORM_DICT = copy.deepcopy(nepi_nav.BLANK_TRANSFORM_DICT)

    BLANK_NAVPOSE_COMP_DICT = {
            'init_topic': "",
            'init_transform': copy.deepcopy(ZERO_TRANSFORM_DICT),
            'init_options': ['ONCE','TIMED','ALLWAYS'],
            'init_option': 'ALLWAYS',
            'init_timed_sec': 1,
            'update_topic': "",
            'update_transform': copy.deepcopy(ZERO_TRANSFORM_DICT),
            'offset_topic': "",
            'offset_transform': copy.deepcopy(ZERO_TRANSFORM_DICT),
            'reset_topic': "",
            'reset_transform': copy.deepcopy(ZERO_TRANSFORM_DICT),
            'resets_on_crossing': False,
            'resets_crossing': 0
        }
    
    BLANK_TIMES = {
            'times': [0,0,0,0,0,0,0],
            'last_time': 0.0
        }

    BLANK_SUB = {
            'topic': "None",
            'msg': "",
            'sub': None,
            'subs_dict': {
                'None': [] # Frames and Components Lists Added if Subscribed
            }
        }

    BLANK_AVIAL_TOPIC = {
            'topics': [],
            'msgs': [],
        }
    
    BLANK_CONNECT_DICT = {
        'location': copy.deepcopy(BLANK_NAVPOSE_COMP_DICT),
        'heading': copy.deepcopy(BLANK_NAVPOSE_COMP_DICT),
        'orientation': copy.deepcopy(BLANK_NAVPOSE_COMP_DICT),
        'position': copy.deepcopy(BLANK_NAVPOSE_COMP_DICT),
        'altitude': copy.deepcopy(BLANK_NAVPOSE_COMP_DICT),
        'depth': copy.deepcopy(BLANK_NAVPOSE_COMP_DICT),
        'pan_tilt': copy.deepcopy(BLANK_NAVPOSE_COMP_DICT)
    }

    BLANK_STATES_DICT = {
        'location': None,
        'heading': None,
        'orientation': None,
        'position': None,
        'altitude': None,
        'depth': None,
        'pan_tilt': None,
    }

    BLANK_TIMES_DICT = {
        'location': copy.deepcopy(BLANK_TIMES),
        'heading': copy.deepcopy(BLANK_TIMES),
        'orientation': copy.deepcopy(BLANK_TIMES),
        'position': copy.deepcopy(BLANK_TIMES),
        'altitude': copy.deepcopy(BLANK_TIMES),
        'depth': copy.deepcopy(BLANK_TIMES),
        'pan_tilt': copy.deepcopy(BLANK_TIMES)
    }

    BLANK_SUBS_DICT = {
        'None': copy.deepcopy(BLANK_SUB)
    }

    BLANK_TRANSFORMS_DICT = {
        'location': copy.deepcopy(ZERO_TRANSFORM_DICT),
        'heading': copy.deepcopy(ZERO_TRANSFORM_DICT),
        'orientation': copy.deepcopy(ZERO_TRANSFORM_DICT),
        'position': copy.deepcopy(ZERO_TRANSFORM_DICT),
        'altitude': copy.deepcopy(ZERO_TRANSFORM_DICT),
        'depth': copy.deepcopy(ZERO_TRANSFORM_DICT),
        'pan_tilt': copy.deepcopy(ZERO_TRANSFORM_DICT)
    }


    node_namespace = "mgr_navpose"

    node_if = None

    save_data_if = None
    data_products_list = []
    navposes_save_dict = dict()
    
    navposes_init_frames = [NAVPOSE_BASE_FRAME]

    status_msg = MgrNavPoseStatus()
    status_published = False
    navposes_status_msg = NavPosesStatus()
    caps_response = MgrNavPoseCapabilitiesQueryResponse()


    frame_nav = 'ENU'
    frame_alt = 'WGS84'
    frame_depth = 'DEPTH'
    navpose_system_dict = dict()

    navposes_settings_dict = dict()
    last_navposes_settings_dict = dict()
    navposes_settings_dict_lock = threading.Lock()


    navposes_source_dict = dict()
    navposes_source_states_dict = dict()
    navposes_source_times_dict = dict()
    navposes_source_dict_lock = threading.Lock()


    navposes_fixed_dict = dict()
    navposes_fixed_dict_lock = threading.Lock()

    navposes_init_dict = dict()
    navposes_init_states_dict = dict()
    navposes_init_times_dict = dict()
    navposes_init_dict_lock = threading.Lock()


    navposes_update_dict = dict()
    navposes_update_states_dict = dict()
    navposes_update_times_dict = dict()
    navposes_update_dict_lock = threading.Lock()


    navposes_offset_dict = dict()
    navposes_offset_states_dict = dict()
    navposes_offset_times_dict = dict()
    navposes_offset_dict_lock = threading.Lock()

    navposes_reset_dict = dict()
    navposes_reset_states_dict = dict()
    navposes_reset_times_dict = dict()
    navposes_reset_dict_lock = threading.Lock()

    
    navposes_pubs_dict = dict()
    navposes_pubs_dict_lock = threading.Lock()

    max_pub_rate = MAX_PUB_RATE
    last_navposes_pub_time = nepi_utils.get_time()

    navposes_solution_dict = dict()
    navposes_solution_dict_lock = threading.Lock()


    avail_topics_dict = {
        'all_topics_dict': dict(),
        'location': copy.deepcopy(BLANK_AVIAL_TOPIC),
        'heading': copy.deepcopy(BLANK_AVIAL_TOPIC),
        'orientation': copy.deepcopy(BLANK_AVIAL_TOPIC),
        'position': copy.deepcopy(BLANK_AVIAL_TOPIC),
        'altitude': copy.deepcopy(BLANK_AVIAL_TOPIC),
        'depth': copy.deepcopy(BLANK_AVIAL_TOPIC),
        'pan_tilt': copy.deepcopy(BLANK_AVIAL_TOPIC)
    }

    navpose_subs_registered = []
    navpose_subs_connecting = []
    navpose_subs_connected = []
    navpose_subs_dict = copy.deepcopy(BLANK_SUBS_DICT)
    navpose_subs_dict_lock = threading.Lock()


    navposes_pub_times_dict = dict()
    navposes_pub_msg_dict = dict()
    navposes_pub_fixed_msg_dict = dict()
    navpose_pubs_published = False

    # publish_status runs on the status timer, the updater, the connection and
    # topic loops and every settings callback, and fills shared status messages,
    # so one caller at a time
    status_lock = threading.RLock()

    

    active_nodes = []
    active_topics = []
    active_topic_types = []
    active_services = []

    navposes_filenames_dict = dict()

    sync_transforms = False

    #######################
    ### Node Initialization
    DEFAULT_NODE_NAME = "navpose_mgr" # Can be overwitten by luanch command
    def __init__(self):
        #### APP NODE INIT SETUP ####
        nepi_sdk.init_node(name= self.DEFAULT_NODE_NAME)
        nepi_sdk.sleep(5)
        self.class_name = type(self).__name__
        self.base_namespace = nepi_sdk.get_base_namespace()
        self.node_name = nepi_sdk.get_node_name()
        self.node_namespace = nepi_sdk.get_node_namespace()

        ##############################  
        # Create Msg Class
        self.msg_if = MsgIF()
        self.msg_if.pub_info("Starting Initialization Processes", color = 'GREEN')


        ##############################
        # Initialize Class Variables
        
        self.msg_if.pub_debug("Waiting for Config Mgr")
        config_folders = nepi_system.get_config_folders()

       
        self.caps_response.frame_nav_options = self.NAVPOSE_NAV_FRAME_OPTIONS 
        self.caps_response.frame_alt_options = self.NAVPOSE_ALT_FRAME_OPTIONS
        self.caps_response.frame_depth_options = self.NAVPOSE_DEPTH_FRAME_OPTIONS

    



        self.initCb(do_updates = False)

        ##############################
        ### Setup Node

        # Configs Config Dict ####################
        self.CFGS_DICT = {
                'init_callback': self.initCb,
                'reset_callback': self.resetCb,
                'factory_reset_callback': self.factoryResetCb,
                'init_configs': True,
                'namespace': self.node_namespace
        }

        # Params Config Dict ####################
        self.PARAMS_DICT = {
            'navposes_settings_dict': {
                'namespace': self.node_namespace,
                'factory_val': self.navposes_settings_dict
            },
            'navposes_fixed_dict': {
                'namespace': self.node_namespace,
                'factory_val': self.navposes_fixed_dict
            },
            'frame_nav': {
                'namespace': self.node_namespace,
                'factory_val': self.frame_nav
            },
            'frame_alt': {
                'namespace': self.node_namespace,
                'factory_val': self.frame_alt
            },
            'frame_depth': {
                'namespace': self.node_namespace,
                'factory_val': self.frame_depth
            },
            'sync_transforms': {
                'namespace': self.node_namespace,
                'factory_val': self.sync_transforms
            },

            
        }

        # Services Config Dict ####################
        self.SRVS_DICT = {
            'capabilities_query': {
                'namespace': self.node_namespace,
                'topic': 'capabilities_query',
                'srv': MgrNavPoseCapabilitiesQuery,
                'req': MgrNavPoseCapabilitiesQueryRequest(),
                'resp': MgrNavPoseCapabilitiesQueryResponse(),
                'callback': self._navposeCapsQueryHandler
            },
            'navpose_query': {
                'namespace': self.node_namespace,
                'topic': 'navpose_query',
                'srv': NavPosesQuery,
                'req': NavPosesQueryRequest(),
                'resp': NavPosesQueryResponse(),
                'callback': self._navposesDataQueryHandler
            }
        }


        # Publishers Config Dict ####################
        self.PUBS_DICT = {
            'status_pub': {
                'namespace': self.node_namespace,
                'topic': 'status',
                'msg': MgrNavPoseStatus,
                'qsize': 1,
                'latch': True
            },
            'navposes_status_pub': {
                'namespace': self.base_namespace + '/navposes',
                'topic': 'status',
                'msg': NavPosesStatus,  # This should be the correct message type
                'qsize': 1,
                'latch': False
            }
        }

        # Subscribers Config Dict ####################
        self.SUBS_DICT = {
            'set_sync_transforms': {
                'namespace': self.node_namespace,
                'topic': 'set_sync_transforms',
                'msg': Bool,
                'qsize': 1,
                'callback': self._setSyncTransformsCb, 
                'callback_args': ()
            },
            'set_frame_nav': {
                'namespace': self.node_namespace,
                'topic': 'set_frame_nav',
                'msg': String,
                'qsize': 1,
                'callback': self._setFrameNavCb, 
                'callback_args': ()
            },
            'set_frame_alt': {
                'namespace': self.node_namespace,
                'topic': 'set_frame_alt',
                'msg': String,
                'qsize': 1,
                'callback': self._setFrameAltCb, 
                'callback_args': ()
            },
            'set_frame_depth': {
                'namespace': self.node_namespace,
                'topic': 'set_frame_depth',
                'msg': String,
                'qsize': 1,
                'callback': self._setFrameDepthCb, 
                'callback_args': ()
            },
            'add_frame': {
                'namespace': self.node_namespace,
                'topic': 'add_frame',
                'msg': UpdateString,
                'qsize': 1,
                'callback': self._addFrameCb, 
                'callback_args': ()
            },
            'copy_frame': {
                'namespace': self.node_namespace,
                'topic': 'copy_frame',
                'msg': UpdateString,
                'qsize': 1,
                'callback': self._copyFrameCb, 
                'callback_args': ()
            },
            'delete_frame': {
                'namespace': self.node_namespace,
                'topic': 'delete_frame',
                'msg': String,
                'qsize': 1,
                'callback': self._deleteFrameCb, 
                'callback_args': ()
            },
            'reset_frame': {
                'namespace': self.node_namespace,
                'topic': 'reset_frame',
                'msg': String,
                'qsize': 1,
                'callback': self._resetFrameCb, 
                'callback_args': ()
            },
            'reset_frame_navpose': {
                'namespace': self.node_namespace,
                'topic': 'reset_frame_navpose',
                'msg': String,
                'qsize': 1,
                'callback': self._resetFrameNavposeCb,
                'callback_args': ()
            },
            'rename_frame': {
                'namespace': self.node_namespace,
                'topic': 'rename_frame',
                'msg': UpdateString,
                'qsize': 1,
                'callback': self._renameFrameCb,
                'callback_args': ()
            },
            'set_frame_apply_transforms': {
                'namespace': self.node_namespace,
                'topic': 'set_frame_apply_transforms',
                'msg': UpdateBool,
                'qsize': 1,
                'callback': self._setFrameApplyTransformsCb, 
                'callback_args': ()
            },
            'set_frame_description': {
                'namespace': self.node_namespace,
                'topic': 'set_frame_description',
                'msg': UpdateString,
                'qsize': 1,
                'callback': self._setFrameDescriptionCb, 
                'callback_args': ()
            },
            'set_frame_max_rate': {
                'namespace': self.node_namespace,
                'topic': 'set_frame_max_rate',
                'msg': UpdateFloat,
                'qsize': 1,
                'callback': self._setFramePublishRateCb, 
                'callback_args': ()
            },
            'set_frame_fixed_navpose': {
                'namespace': self.node_namespace,
                'topic': 'set_frame_fixed_navpose',
                'msg': UpdateNavPose,
                'qsize': 1,
                'callback': self. _setFrameFixedNavPoseCb, 
                'callback_args': ()
            },
            'clear_frame_fixed_navpose': {
                'namespace': self.node_namespace,
                'topic': 'clear_frame_fixed_navpose',
                'msg': String,
                'qsize': 1,
                'callback': self._clearFrameFixedNavPoseCb, 
                'callback_args': ()
            },
            'set_frame_comp_topic': {
                'namespace': self.node_namespace,
                'topic': 'set_frame_comp_topic',
                'msg': UpdateString,
                'qsize': 1,
                'callback': self._setFrameCompTopicCb, 
                'callback_args': ()
            },
            'set_frame_comp_transform': {
                'namespace': self.node_namespace,
                'topic': 'set_frame_comp_transform',
                'msg': UpdateTransform,
                'qsize': 1,
                'callback': self._setFrameCompTransformCb, 
                'callback_args': ()
            },
            'clear_frame_comp_transform': {
                'namespace': self.node_namespace,
                'topic': 'clear_frame_comp_transform',
                'msg': UpdateString,
                'qsize': 1,
                'callback': self._clearFrameCompTransformCb, 
                'callback_args': ()
            },
            'set_frame_comp_option': {
                'namespace': self.node_namespace,
                'topic': 'set_frame_comp_option',
                'msg': UpdateString,
                'qsize': 1,
                'callback': self._setFrameCompOptionCb, 
                'callback_args': ()
            },
            'reset_frame_comp_init_state': {
                'namespace': self.node_namespace,
                'topic': 'reset_frame_comp_init_state',
                'msg': UpdateString,
                'qsize': 1,
                'callback': self._resetFrameCompInittateCb, 
                'callback_args': ()
            },
            'reset_frame_comp_init_timed_sec': {
                'namespace': self.node_namespace,
                'topic': 'reset_frame_comp_init_timed_sec',
                'msg': UpdateFloat,
                'qsize': 1,
                'callback': self._setFrameCompInitTimedSecCb, 
                'callback_args': ()
            },
            'set_frame_comp_resets_on_crossing': {
                'namespace': self.node_namespace,
                'topic': 'set_frame_comp_resets_on_crossing',
                'msg': UpdateBool,
                'qsize': 1,
                'callback': self._setFrameCompUpdateResetsOnCrossingCb, 
                'callback_args': ()
            },
            'set_frame_comp_resets_crossing': {
                'namespace': self.node_namespace,
                'topic': 'set_frame_comp_resets_crossing',
                'msg': UpdateFloat,
                'qsize': 1,
                'callback': self._setFrameCompUpdateResetsCrossingCb, 
                'callback_args': ()
            },
            'system_status': {
                'msg': MgrSystemStatus,
                'namespace': self.base_namespace,
                'topic': 'status',
                'qsize': 5,
                'callback': self._systemStatusCb
            }
        }


        # Create Node Class ####################
        self.node_if = NodeClassIF(
                        configs_dict = self.CFGS_DICT,
                        params_dict = self.PARAMS_DICT,
                        services_dict = self.SRVS_DICT,
                        pubs_dict = self.PUBS_DICT,
                        subs_dict = self.SUBS_DICT,
                        msg_if = self.msg_if
        )

        #ready = self.node_if.wait_for_ready()
        nepi_sdk.wait()
     

        ##############################
        # Set up save data services ########################################################
        factory_data_rates = {}
        for frame_name in self.navposes_settings_dict.keys():
            if frame_name not in self.data_products_list:
                self.data_products_list.append(frame_name)
        for d in self.data_products_list:
            factory_data_rates[d] = [1.0, 0.0, 100] # Default to 0Hz save rate, set last save = 0.0, max rate = 100Hz
            if d == 'navposes':
                factory_data_rates[d][0] = self.MAX_PUB_RATE
        sd_namespace = self.node_namespace
        self.save_data_if = SaveDataIF(namespace = sd_namespace, data_products = self.data_products_list, factory_rate_dict = factory_data_rates)

        nepi_sdk.sleep(1)

        if self.save_data_if is not None:
            self.status_msg.save_data_topic = self.save_data_if.get_namespace()
            self.navposes_status_msg.save_data_topic = self.status_msg.save_data_topic
            self.msg_if.pub_info("Using save_data namespace: " + str(self.status_msg.save_data_topic))

        
        ######################
        # initialize variables from param server

        self.initCb(do_updates = True)
        ##############################
        # Start Node Processes
        nepi_sdk.start_timer_process(1.0, self._updaterCb, oneshot = True)
        nepi_sdk.start_timer_process(5.0, self._updateAvailTopicsCb, oneshot = True)
        nepi_sdk.start_timer_process(1.0, self._updateConnectionsCb, oneshot = True)
        nepi_sdk.start_timer_process(1.0, self._getPublishSaveDataCb, oneshot = True)

        status_pub_rate = 5
        status_delay = float(1) / status_pub_rate 
        nepi_sdk.start_timer_process(status_delay, self._publishStatusCb)

        ##############################
        ## Initiation Complete
        self.msg_if.pub_info("Initialization Complete", color = 'GREEN')
        nepi_sdk.spin()


    def initCb(self,do_updates = False):
        if self.node_if is not None:
            navposes_settings_dict = self.node_if.get_param('navposes_settings_dict')
            #self.msg_if.pub_debug("Init got NavPoses Dict with navposes_settings_dict: " + str(navposes_settings_dict))
            if navposes_settings_dict is not None:
                for frame in navposes_settings_dict.keys():
                    if 'connect_dict' not in navposes_settings_dict[frame].keys():
                        navposes_settings_dict[frame]['connect_dict'] = self.BLANK_CONNECT_DICT
                    for comp_name in self.BLANK_CONNECT_DICT:
                        if comp_name not in navposes_settings_dict[frame]['connect_dict'].keys():
                            navposes_settings_dict[frame]['connect_dict'][comp_name] = copy.deepcopy(self.BLANK_NAVPOSE_COMP_DICT)
                        comp_dict = navposes_settings_dict[frame]['connect_dict'][comp_name]
                        for key in self.BLANK_NAVPOSE_COMP_DICT.keys():
                            if key not in comp_dict.keys():
                                navposes_settings_dict[frame]['connect_dict'][comp_name][key] = self.BLANK_NAVPOSE_COMP_DICT[key]
            else:
                navposes_settings_dict = dict()

            self.navposes_settings_dict_lock.acquire()
            self.navposes_settings_dict = navposes_settings_dict
            self.navposes_settings_dict_lock.release()
            #self.msg_if.pub_debug("Updated NavPoses Dict with navposes_settings_dict: " + str(self.navposes_settings_dict))

            # Saved fixed navposes, merged over a blank navpose so a dict saved before
            # a navpose key existed still carries every key.
            saved_fixed_dict = self.node_if.get_param('navposes_fixed_dict')
            navposes_fixed_dict = dict()
            if isinstance(saved_fixed_dict, dict):
                for frame in saved_fixed_dict.keys():
                    navpose_fixed = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
                    if isinstance(saved_fixed_dict[frame], dict):
                        navpose_fixed.update(saved_fixed_dict[frame])
                    navposes_fixed_dict[frame] = navpose_fixed
            self.navposes_fixed_dict_lock.acquire()
            self.navposes_fixed_dict = navposes_fixed_dict
            self.navposes_fixed_dict_lock.release()


            self.frame_nav = self.node_if.get_param('frame_nav')
            self.frame_alt = self.node_if.get_param('frame_alt')
            self.frame_depth = self.node_if.get_param('frame_depth')

            self.sync_transforms = self.node_if.get_param('sync_transforms')

 
            if do_updates == True:

                # Restore every saved frame, not only the init frames. A saved
                # frame left out here stays listed in the status, with its
                # topics, but gets no publishers and no topic subscriptions, so
                # after a restart it never publishes a solution.
                frame_names = list(self.navposes_init_frames)
                for frame_name in navposes_settings_dict.keys():
                    if frame_name not in frame_names:
                        frame_names.append(frame_name)
                for frame_name in frame_names:
                    if frame_name in navposes_settings_dict.keys():
                        navpose_settings_dict = navposes_settings_dict[frame_name]
                    else:
                        navpose_settings_dict = None
                    self.addNavpose(frame_name, init_dict_entry = navpose_settings_dict, do_updates = False)
                    
                #self.msg_if.pub_debug("Initializing NavPoses Dict with navpose_settings_dict: " + str(self.navposes_settings_dict))
                self.updateNavposesData()

            self.navposes_settings_dict_lock.acquire()
            self.navposes_settings_dict = copy.deepcopy(navposes_settings_dict)
            self.navposes_settings_dict_lock.release()
            
            self.publish_status()
            self.node_if.set_param('navposes_settings_dict',self.navposes_settings_dict)
            self.node_if.save_config()

    def resetCb(self,do_updates = True):
        if self.node_if is not None:
            pass
        if do_updates == True:
            pass
        self.initCb(do_updates = do_updates)


    def factoryResetCb(self,do_updates = True):
        self.aifs_classes_dict = dict()
        self.aif_classes_dict = dict()
        if self.node_if is not None:
            pass
        if do_updates == True:
            pass
        self.initCb(do_updates = do_updates)


    ######################
    ### Navpose Mgr Functions

    def _updaterCb(self, timer):
        # Each manager loop re-arms itself even when a pass fails, so one bad pass
        # (such as a frame deleted mid-pass) can never stop it for good
        try:
            self.updateNavposesData()
        except Exception as e:
            self.msg_if.pub_warn("Failed to update navpose frames: " + str(e), throttle_s = 10)
        nepi_sdk.start_timer_process(1.0, self._updaterCb, oneshot = True)

    def updateNavposesData(self):

        # Frames are added and removed from other threads. Every per-frame dict
        # copied here gains and loses keys under this lock (addNavpose,
        # resetFrameNavpose, removeNavpose), and a copy that overlapped such a
        # change would raise.
        with self.navposes_settings_dict_lock:
            navposes_settings_dict = copy.deepcopy(self.navposes_settings_dict)
            navposes_source_times_dict = copy.deepcopy(self.navposes_source_times_dict)
            navposes_init_times_dict = copy.deepcopy(self.navposes_init_times_dict)
            navposes_update_times_dict = copy.deepcopy(self.navposes_update_times_dict)
            navposes_offset_times_dict = copy.deepcopy(self.navposes_offset_times_dict)
            navposes_reset_times_dict = copy.deepcopy(self.navposes_reset_times_dict)

        frames = list(navposes_settings_dict.keys())
     

        navpose_frames = []
        navpose_topics = []
        for frame_name in frames:
            if frame_name in navposes_settings_dict.keys():
                navpose_frames.append(frame_name)
                if 'namespace' not in navposes_settings_dict[frame_name].keys():
                    navposes_settings_dict[frame_name]['namespace'] = ''
                navpose_topics.append(navposes_settings_dict[frame_name]['namespace'])



       
        ############
        ## Update System NavPoses Dict
        last_navpose_system_dict = copy.deepcopy(self.navpose_system_dict)
        navpose_system_dict = dict()
        navpose_system_dict['frame_nav'] = self.frame_nav
        navpose_system_dict['frame_alt'] = self.frame_alt
        navpose_system_dict['frame_depth'] = self.frame_depth

        navpose_system_dict['navpose_options'] = list(navpose_system_dict.keys())     

        navpose_system_dict['navpose_pub_topics'] = navpose_topics
        self.navpose_system_dict = navpose_system_dict
        if last_navpose_system_dict != navpose_system_dict:
            nepi_system.set_navposes_dict(navpose_system_dict)

        
        ############
        # Update Caps Response
        self.caps_response.navpose_frames = navpose_frames
        self.caps_response.navpose_frames_topics = navpose_topics


        ############
        ## Update Status Message
        

        navpose_solution_msg_list = []


        for frame_name in navpose_frames:
    

            if frame_name in navposes_settings_dict.keys():
            

                connect_dict = navposes_settings_dict[frame_name]['connect_dict']

                #self.msg_if.pub_debug("Updating NavPose dict for frame: " + str(frame_name) + " connect_dict: " + str(connect_dict))
                comp_names = list(self.BLANK_CONNECT_DICT.keys())



                
                comp_infos_msg = []
                for comp_name in comp_names:

                    comp_info_msg = NavPoseComponent()
                    
                    comp_info_msg.comp_name = comp_name
                    init_topic = connect_dict[comp_name]['init_topic']
                    update_topic = connect_dict[comp_name]['update_topic']
                    offset_topic = connect_dict[comp_name]['offset_topic']
                    reset_topic = connect_dict[comp_name]['reset_topic']
                    

                    ########
                    # Update comp init topics

                    comp_info_msg.init_topic = init_topic
                    comp_info_msg.init_topic_msg = self.avail_topics_dict['all_topics_dict'].get(init_topic, '')

                    avail_topics_dict = copy.deepcopy(self.avail_topics_dict)
                    available_init_topics = []
                    available_init_topic_msgs = []
                    for i, topic in enumerate(avail_topics_dict[comp_name]['topics']):
                        if topic != init_topic and topic != update_topic:
                            available_init_topics.append(avail_topics_dict[comp_name]['topics'][i])
                            available_init_topic_msgs.append(avail_topics_dict[comp_name]['msgs'][i])
                    comp_info_msg.available_init_topics = available_init_topics
                    comp_info_msg.available_init_topic_msgs = available_init_topic_msgs


                    comp_info_msg.init_topic_available = (init_topic in list(self.avail_topics_dict['all_topics_dict'].keys())) or init_topic == 'Fixed'
                    comp_info_msg.init_topic_connecting = (init_topic in self.navpose_subs_connecting)
                    init_connected = (init_topic in self.navpose_subs_connected) and init_topic != 'Fixed'
                    comp_info_msg.init_topic_connected =  init_connected or init_topic == 'Fixed'

                    if frame_name in navposes_init_times_dict.keys():
                        if comp_name in navposes_init_times_dict[frame_name].keys():
                            times_dict = navposes_init_times_dict[frame_name][comp_name]
                            times = times_dict['times']
                            avg_times = sum(times)/len(times)
                            if avg_times > .01:
                                avg_rate = float(1.0) / avg_times
                            else:
                                avg_rate = 0
                            comp_info_msg.init_topic_avg_rate = round( avg_rate, 3)
                            if avg_rate != 0:
                                comp_info_msg.init_topic_last_time = round( nepi_utils.get_time() - times_dict['last_time'], 3)

                    transform_dict = connect_dict[comp_name]['init_transform']
                    transform_dict['update_ref_description'] = init_topic
                    transform_dict['end_ref_description'] = frame_name
                    transform_dict = nepi_nav.check_transform_dict(transform_dict)
                    connect_dict[comp_name]['init_transform'] = transform_dict
                    comp_info_msg.init_topic_transform = nepi_nav.convert_transform_dict2msg(transform_dict)

                    comp_info_msg.init_options_list = connect_dict[comp_name]['init_options']
                    comp_info_msg.init_option = connect_dict[comp_name]['init_option']
                    comp_info_msg.init_timed_sec = connect_dict[comp_name]['init_timed_sec']

                    ########
                    # Update Update topics
                    comp_info_msg.update_topic = update_topic
                    avail_topics_dict = copy.deepcopy(self.avail_topics_dict)
                    available_update_topics = []
                    available_update_topic_msgs = []
                    for i, topic in enumerate(avail_topics_dict[comp_name]['topics']):
                        if topic != init_topic and topic != offset_topic:
                            available_update_topics.append(avail_topics_dict[comp_name]['topics'][i])
                            available_update_topic_msgs.append(avail_topics_dict[comp_name]['msgs'][i])
                    comp_info_msg.available_update_topics = available_update_topics
                    comp_info_msg.available_update_topic_msgs = available_update_topic_msgs

                    comp_info_msg.update_topic_available = (update_topic in list(self.avail_topics_dict['all_topics_dict'].keys()))
                    comp_info_msg.update_topic_connecting = (update_topic in self.navpose_subs_connecting)
                    comp_info_msg.update_topic_connected =  (update_topic in self.navpose_subs_connected)

                    if frame_name in navposes_update_times_dict.keys():
                        if comp_name in navposes_update_times_dict[frame_name].keys():
                            times_dict = navposes_update_times_dict[frame_name][comp_name]
                            times = times_dict['times']
                            avg_times = sum(times)/len(times)
                            if avg_times > .01:
                                avg_rate = float(1.0) / avg_times
                            else:
                                avg_rate = 0
                            comp_info_msg.update_topic_avg_rate = round( avg_rate, 3)
                            if avg_rate != 0:
                                comp_info_msg.update_topic_last_time = round( nepi_utils.get_time() - times_dict['last_time'], 3)

                    transform_dict = connect_dict[comp_name]['update_transform']
                    transform_dict['update_ref_description'] = update_topic
                    transform_dict['end_ref_description'] = frame_name
                    transform_dict = nepi_nav.check_transform_dict(transform_dict)
                    connect_dict[comp_name]['update_transform'] = transform_dict
                    comp_info_msg.update_topic_transform = nepi_nav.convert_transform_dict2msg(transform_dict)

                    ########
                    # Update Offset topics
                    comp_info_msg.offset_topic = offset_topic

                    avail_topics_dict = copy.deepcopy(self.avail_topics_dict)
                    available_offset_topics = []
                    available_offset_topic_msgs = []
                    for i, topic in enumerate(avail_topics_dict[comp_name]['topics']):
                        if topic != init_topic and topic != update_topic:
                            available_offset_topics.append(avail_topics_dict[comp_name]['topics'][i])
                            available_offset_topic_msgs.append(avail_topics_dict[comp_name]['msgs'][i])
                    comp_info_msg.available_offset_topics = available_offset_topics
                    comp_info_msg.available_offset_topic_msgs = available_offset_topic_msgs


                    comp_info_msg.offset_topic_available = (offset_topic in list(self.avail_topics_dict['all_topics_dict'].keys()))
                    comp_info_msg.offset_topic_connecting = (offset_topic in self.navpose_subs_connecting)
                    offset_connected = (offset_topic in self.navpose_subs_connected)
                    comp_info_msg.offset_topic_connected =  offset_connected

                    if frame_name in navposes_offset_times_dict.keys():
                        if comp_name in navposes_offset_times_dict[frame_name].keys():
                            times_dict = navposes_offset_times_dict[frame_name][comp_name]
                            times = times_dict['times']
                            avg_times = sum(times)/len(times)
                            if avg_times > .01:
                                avg_rate = float(1.0) / avg_times
                            else:
                                avg_rate = 0
                            comp_info_msg.reset_topic_avg_rate = round( avg_rate, 3)
                            if avg_rate != 0:
                                comp_info_msg.offset_topic_last_time = round( nepi_utils.get_time() - times_dict['last_time'], 3)

                    transform_dict = connect_dict[comp_name]['offset_transform']
                    transform_dict['update_ref_description'] = offset_topic
                    transform_dict['end_ref_description'] = frame_name
                    transform_dict = nepi_nav.check_transform_dict(transform_dict)
                    connect_dict[comp_name]['offset_transform'] = transform_dict
                    comp_info_msg.offset_topic_transform = nepi_nav.convert_transform_dict2msg(transform_dict)



                    ########
                    # Update Reset topics
                    comp_info_msg.reset_topic = reset_topic

                    avail_topics_dict = copy.deepcopy(self.avail_topics_dict)
                    available_reset_topics = []
                    available_reset_topic_msgs = []
                    for i, topic in enumerate(avail_topics_dict[comp_name]['topics']):
                        if topic != init_topic and topic != update_topic:
                            available_reset_topics.append(avail_topics_dict[comp_name]['topics'][i])
                            available_reset_topic_msgs.append(avail_topics_dict[comp_name]['msgs'][i])
                    comp_info_msg.available_reset_topics = available_reset_topics
                    comp_info_msg.available_reset_topic_msgs = available_reset_topic_msgs


                    comp_info_msg.reset_topic_available = (reset_topic in list(self.avail_topics_dict['all_topics_dict'].keys()))
                    comp_info_msg.reset_topic_connecting = (reset_topic in self.navpose_subs_connecting)
                    reset_connected = (reset_topic in self.navpose_subs_connected)
                    comp_info_msg.reset_topic_connected =  reset_connected

                    comp_info_msg.reset_resets_on_crossing =  connect_dict[comp_name]['resets_on_crossing']
                    comp_info_msg.reset_resets_crossing =  connect_dict[comp_name]['resets_crossing']


                    if frame_name in navposes_reset_times_dict.keys():
                        if comp_name in navposes_reset_times_dict[frame_name].keys():
                            times_dict = navposes_reset_times_dict[frame_name][comp_name]
                            times = times_dict['times']
                            avg_times = sum(times)/len(times)
                            if avg_times > .01:
                                avg_rate = float(1.0) / avg_times
                            else:
                                avg_rate = 0
                            comp_info_msg.reset_topic_avg_rate = round( avg_rate, 3)
                            if avg_rate != 0:
                                comp_info_msg.offset_topic_last_time = round( nepi_utils.get_time() - times_dict['last_time'], 3)

                    transform_dict = connect_dict[comp_name]['reset_transform']
                    transform_dict['update_ref_description'] = reset_topic
                    transform_dict['end_ref_description'] = frame_name
                    transform_dict = nepi_nav.check_transform_dict(transform_dict)
                    connect_dict[comp_name]['reset_transform'] = transform_dict
                    comp_info_msg.reset_topic_transform = nepi_nav.convert_transform_dict2msg(transform_dict)


                    #####
                    # Update has comp
                    comp_info_msg.has_component = comp_info_msg.init_topic_connected
                    comp_infos_msg.append(comp_info_msg)

                solution_msg = NavPoseSolution()
                solution_msg.frame_name = frame_name

                namespace = navposes_settings_dict[frame_name]['namespace'] 
                solution_msg.frame_namespace = namespace     
                solution_msg.navpose_topic = os.path.join(namespace,'navpose')
                solution_msg.navpose_fixed_topic = os.path.join(namespace,'/fixed/navpose')
                # navpose_component_topics = []
                # for navpose_name in self.NAVPOSE_COMPONENT_NAMES:
                #     navpose_component_topics.append( os.path.join(namespace,navpose_name))
                # solution_msg.navpose_component_topics = navpose_component_topics


                states_true = 0
                states_false = 0
                if frame_name in self.navposes_init_states_dict.keys():
                    states_dict = self.navposes_init_states_dict[frame_name]
                    for comp_name in states_dict.keys():
                        if states_dict[comp_name] == False:
                            states_false += 1                
                        elif states_dict[comp_name] == True:
                            states_true += 1
                solution_msg.has_inited = states_false == 0 and states_true > 0

                states_true = 0
                states_false = 0
                if frame_name in self.navposes_update_states_dict.keys():
                    states_dict = self.navposes_update_states_dict[frame_name]
                    for comp_name in states_dict.keys():
                        if states_dict[comp_name] == False:
                            states_false += 1                
                        elif states_dict[comp_name] == True:
                            states_true += 1
                solution_msg.has_sourced = states_false == 0 and states_true > 0

                states_true = 0
                states_false = 0
                if frame_name in self.navposes_source_states_dict.keys():
                    states_dict = self.navposes_source_states_dict[frame_name]
                    for comp_name in states_dict.keys():
                        if states_dict[comp_name] == False:
                            states_false += 1                
                        elif states_dict[comp_name] == True:
                            states_true += 1          
                solution_msg.has_updated = states_false == 0 and states_true > 0

                state = False
                if frame_name in self.navposes_settings_dict.keys():
                    info_dict = self.navposes_settings_dict[frame_name]
                    if 'connect_dict' in info_dict.keys():
                        for comp_name in info_dict['connect_dict'].keys():
                            if info_dict['connect_dict'][comp_name]['init_topic'] == 'Fixed':
                                state = True            
                solution_msg.has_fixed = state


                state = False
                if frame_name in self.navposes_solution_dict.keys():
                    navpose_dict = self.navposes_solution_dict[frame_name]
                    state = navpose_dict['has_pan_tilt']           
                solution_msg.has_pan_tilt = state

                solution_msg.max_pub_rate = navposes_settings_dict[frame_name]['max_pub_rate']
                if 'apply_transforms' not in navposes_settings_dict[frame_name].keys():
                    apply_transforms = True
                else:
                    apply_transforms = navposes_settings_dict[frame_name]['apply_transforms']
                solution_msg.apply_transforms = apply_transforms

                if frame_name in self.navposes_pub_times_dict.keys():
                    times_dict = self.navposes_pub_times_dict[frame_name]
                    times = times_dict['times']
                    avg_times = sum(times)/len(times)
                    if avg_times > .01:
                        avg_rate = float(1.0) / avg_times
                    else:
                        avg_rate = 0
                    solution_msg.avg_pub_rate = round( avg_rate, 3)




                solution_msg.components_list = comp_names
                solution_msg.components_info = comp_infos_msg

                navpose_solution_msg_list.append(solution_msg)
                self.navposes_pubs_dict_lock.acquire()
                if frame_name in self.navposes_pubs_dict.keys():
                    self.navposes_pubs_dict[frame_name].publish_pub('config',solution_msg)
                self.navposes_pubs_dict_lock.release()

        self.status_msg.navpose_frames = navpose_frames
        self.status_msg.navpose_frames_topics = navpose_topics
        self.status_msg.navpose_frames_solutions = navpose_solution_msg_list

        for frame_name in list(self.navposes_settings_dict.keys()):
            try:
                self.navposes_settings_dict[frame_name]['ready'] = True
            except:
                pass

        ############
        ## Update Navposes Status Message
        self.navposes_status_msg.navpose_frames = navpose_frames
        self.navposes_status_msg.navpose_frames_topics = navpose_topics

        ###########
        ## Update navposes data
        with self.navposes_settings_dict_lock:
            navposes_settings_now = copy.deepcopy(self.navposes_settings_dict)
        if self.last_navposes_settings_dict != navposes_settings_now:
            self.publish_status()
            if self.node_if is not None:
                # Adding, deleting or renaming a frame changes only these dicts and
                # never writes them to the params, so they are written here before
                # the save, or a deleted frame comes back at the next start
                self.node_if.set_param('navposes_settings_dict', navposes_settings_now)
                with self.navposes_fixed_dict_lock:
                    navposes_fixed_now = copy.deepcopy(self.navposes_fixed_dict)
                self.node_if.set_param('navposes_fixed_dict', navposes_fixed_now)
                self.node_if.save_config()
        self.last_navposes_settings_dict = navposes_settings_now


    def registerCompTopic(self, frame_name, comp_name, topic):
        if topic != '' and topic != 'None' and topic != 'Fixed':
            if topic not in self.navpose_subs_dict.keys():
                    sub_dict = copy.deepcopy(self.BLANK_SUB)
                    sub_dict['topic'] = topic
                    sub_dict['msg'] = ''
                    sub_dict['subs_dict'][frame_name] = [comp_name]
                    sub_dict['has_subs'] = True
                    self.navpose_subs_dict[topic] = sub_dict
            else:
                    if frame_name not in self.navpose_subs_dict[topic]['subs_dict'].keys():
                        self.navpose_subs_dict[topic]['subs_dict'][frame_name] = [comp_name]
                    elif comp_name not in self.navpose_subs_dict[topic]['subs_dict'][frame_name]:
                        self.navpose_subs_dict[topic]['subs_dict'][frame_name].append(comp_name)
            self.msg_if.pub_debug("Registering Updated navpose_subs_dict: " + str(self.navpose_subs_dict))
            if topic not in self.navpose_subs_registered:
                self.msg_if.pub_debug("Registering Comp Topic: " + str(topic) + " " + str(frame_name) + " " + str(comp_name))
                self.navpose_subs_registered.append(topic)

    def subscribeTopic(self, topic):
        success = self.unsubscribeTopic(topic) # Just in case it is registered
        #self.msg_if.pub_debug("Got Subscribe Request for Comp Topic: " + str(topic))
        if success == True and topic != '' and topic != 'None' and topic != 'Fixed' and topic in self.navpose_subs_dict.keys():
                if self.navpose_subs_dict[topic]['sub'] is None:
                    msg = None
                    if topic in self.avail_topics_dict['all_topics_dict'].keys() and topic not in self.navpose_subs_connecting:
                        self.msg_if.pub_info("Subscribing Comp Topic: " + str(topic))
                        msg_type_str = self.avail_topics_dict['all_topics_dict'][topic]
                        # Resolve type string to message class (rospy.Subscriber requires class, not string)
                        for comp_dict in nepi_nav.NAVPOSE_MSG_DICT.values():
                            if msg_type_str in comp_dict:
                                msg = comp_dict[msg_type_str]
                                break
                    if msg is not None:
                        if topic not in self.navpose_subs_connecting:
                            self.navpose_subs_connecting.append(topic)
                        try:
                            self.navpose_subs_connected.remove(topic)
                        except:
                            pass
                        topic_sub = nepi_sdk.create_subscriber(topic, msg, self._compSubCb, queue_size = 1, callback_args= (topic))
                        #self.msg_if.pub_debug("Subscribed to Comp Topic: " + str(topic) + ' with message ' + str(msg))
                        self.navpose_subs_dict_lock.acquire()
                        self.navpose_subs_dict[topic]['msg'] = msg
                        self.navpose_subs_dict[topic]['sub'] = topic_sub
                        self.navpose_subs_dict_lock.release()
                       
                        success = True
        return success





    def unregisterCompTopic(self, frame_name, comp_name, topic):
        if topic != '' and topic != 'None' and topic != 'Fixed' and topic in self.navpose_subs_dict.keys():
            if frame_name in self.navpose_subs_dict[topic]['subs_dict'].keys():
                if comp_name in self.navpose_subs_dict[topic]['subs_dict'][frame_name]:
                    self.navpose_subs_dict[topic]['subs_dict'][frame_name].remove(comp_name)
                    if len(self.navpose_subs_dict[topic]['subs_dict'][frame_name]) == 0:
                        del self.navpose_subs_dict[topic]['subs_dict'][frame_name]

            if len(self.navpose_subs_dict[topic]['subs_dict'].keys()) == 0:
                if topic in self.navpose_subs_registered:
                    #self.msg_if.pub_debug("Unregistering Comp Topic: " + str(topic))
                    self.navpose_subs_registered.remove(topic)



    def unsubscribeTopic(self, topic):
        success = True
        #self.msg_if.pub_debug("Got Unsubscribe Request for Comp Topic: " + str(topic))
        if topic != '' and topic != 'None' and topic != 'Fixed' and topic in self.navpose_subs_dict.keys():
                if self.navpose_subs_dict[topic]['sub'] is not None:
                        self.msg_if.pub_info("Unsubscribing Comp Topic: " + str(topic))

                        self.navpose_subs_dict_lock.acquire()

                        try:
                            self.navpose_subs_dict[topic]['sub'].unregister()
                        except:
                            success = False
                        nepi_sdk.sleep(1)
                        self.navpose_subs_dict[topic]['sub'] = None

                        self.navpose_subs_dict_lock.release()       

                try:
                    self.navpose_subs_connecting.remove(topic)
                except:
                    pass
    
                try:
                    self.navpose_subs_connected.remove(topic)
                except:
                    pass
        return success

    def addNavpose(self, frame_name, description = None, init_dict_entry = None, reset = False, do_updates = True):
        self.msg_if.pub_info("Adding navpose frame: " + str(frame_name))

        if description is None:
            description = frame_name

        data_product = nepi_utils.get_clean_name(frame_name)

        # Reset frame data
        self.msg_if.pub_info("Initializing navpose data for: " + str(frame_name))
        self.navposes_update_dict_lock.acquire()
        self.navposes_update_dict[frame_name] = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
        self.navposes_update_dict_lock.release()

        with self.navposes_fixed_dict_lock:
            navposes_fixed_dict = copy.deepcopy(self.navposes_fixed_dict)
        ### Update From Fixed Navpose
        navpose_fixed = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
        if frame_name in navposes_fixed_dict.keys():
            navpose_fixed = navposes_fixed_dict[frame_name]
        for key in navpose_fixed.keys():
            if navpose_fixed[key] == -999:
                navpose_fixed[key] = 0.0

                
        if frame_name not in self.navposes_settings_dict.keys() or (reset == True and frame_name in self.navposes_settings_dict.keys()):
            self.msg_if.pub_info("Updating navpose entry for: " + str(frame_name))
            if init_dict_entry is None or reset == True:
                info_dict_entry = dict()
                info_dict_entry['frame_name'] = frame_name
                info_dict_entry['data_product'] = data_product
                info_dict_entry['description'] = description
                info_dict_entry['max_pub_rate'] = self.MAX_PUB_RATE
                info_dict_entry['apply_transforms'] = True
                info_dict_entry['connect_dict'] = copy.deepcopy(self.BLANK_CONNECT_DICT)


            elif init_dict_entry is not None:
                init_frame_name = init_dict_entry['frame_name']
                info_dict_entry = copy.deepcopy(init_dict_entry)
                info_dict_entry['frame_name'] = frame_name
                info_dict_entry['data_product'] = data_product
                info_dict_entry['description'] = frame_name
                if 'max_pub_rate' not in info_dict_entry.keys():
                    info_dict_entry['max_pub_rate'] = self.MAX_PUB_RATE
                if 'apply_transforms' not in info_dict_entry.keys():
                    info_dict_entry['apply_transforms'] = True

                connects_dict = copy.deepcopy(self.BLANK_CONNECT_DICT)
                connect_dict = copy.deepcopy(self.BLANK_NAVPOSE_COMP_DICT)
                for comp_name in connects_dict.keys():
                    if comp_name not in info_dict_entry['connect_dict'].keys():
                        info_dict_entry['connect_dict'][comp_name] = connects_dict[comp_name]
                    else:
                        for key in connect_dict.keys():
                            if key not in info_dict_entry['connect_dict'][comp_name].keys():
                                info_dict_entry['connect_dict'][comp_name][key] = connect_dict[key]
                if init_frame_name in navposes_fixed_dict.keys():
                    navpose_fixed = navposes_fixed_dict[init_frame_name]



            clean_name = nepi_utils.get_clean_name(frame_name)
            namespace = self.base_namespace + '/navposes/' +  clean_name 
            info_dict_entry['namespace'] = namespace

            info_dict_entry['ready'] = False
            self.msg_if.pub_info("Registering new navpose: " + str(frame_name))
            self.navposes_settings_dict_lock.acquire()
            self.navposes_settings_dict[frame_name] = info_dict_entry
            self.navposes_settings_dict_lock.release()

            with self.navposes_fixed_dict_lock:
                self.navposes_fixed_dict[frame_name] = navpose_fixed

            

        ###################
        # Update other navpose frame required components
        if frame_name in self.navposes_settings_dict.keys():



            with self.navposes_settings_dict_lock:
                info_dict_entry = copy.deepcopy(self.navposes_settings_dict[frame_name])


            self.msg_if.pub_debug("Updating navpose components for: " + str(frame_name) ) #+ ' : ' + str(info_dict_entry))
            self.navposes_settings_dict[frame_name]['data_product'] = data_product

            if description is not None:
                self.navposes_settings_dict[frame_name]['description'] = description

            

            ###################
            # Add to navposes_pubs_dict      
            namespace = info_dict_entry['namespace']       
            if frame_name not in self.navposes_pubs_dict.keys():
                self.msg_if.pub_info("Creating navpose publishers entries for: " + str(frame_name) + ' : ' + str(data_product))
                # Publishers Config Dict ####################
                PUBS_DICT = dict()
                PUBS_DICT['config'] = {
                    'namespace': namespace,
                    'topic': 'config',
                    'msg': NavPoseSolution,
                    'qsize': 1,
                }
                PUBS_DICT['navpose'] = {
                    'namespace': namespace,
                    'topic': 'navpose',
                    'msg': NavPose,
                    'qsize': 1,
                }
                PUBS_DICT['navpose_status'] = {
                    'namespace': namespace + '/navpose',
                    'topic': 'status',
                    'msg': NavPoseStatus,
                    'qsize': 1,
                }

                PUBS_DICT['navpose_fixed'] = {
                    'namespace': namespace + '/fixed',
                    'topic': 'navpose',
                    'msg': NavPose,
                    'qsize': 1,
                }
                PUBS_DICT['navpose_fixed_status'] = {
                    'namespace': namespace + '/fixed/navpose',
                    'topic': 'status',
                    'msg': NavPoseStatus,
                    'qsize': 1,
                }

                pubs_if = NodePublishersIF(PUBS_DICT,
                                            msg_if = self.msg_if)

                ready = pubs_if.wait_for_ready()
                # pubs = pubs_if.get_pubs()
                # self.msg_if.pub_warn("Created Pubs for Frame: " + str(pubs), data = pubs, throttle_s = 5)
                self.navposes_pubs_dict_lock.acquire()
                self.navposes_pubs_dict[frame_name] = pubs_if
                self.navposes_pubs_dict_lock.release()


            #######################
            # Initialize NavPose Solution Dict
            self.navposes_pub_times_dict[frame_name] = copy.deepcopy(self.BLANK_TIMES)
            self.navposes_pub_msg_dict[frame_name] = NavPose()
            self.navposes_pub_fixed_msg_dict[frame_name] = NavPose()
            self.resetFrameNavpose(frame_name)
        
            ###################
            # Register frame topics if set
            for comp_name in self.BLANK_CONNECT_DICT.keys():
                    info_dict_entry['connect_dict'][comp_name]['connected'] = False
                    info_dict_entry['connect_dict'][comp_name]['avg_rate'] = 0
                    for type_name in ('init_topic', 'update_topic', 'offset_topic'):
                        topic = info_dict_entry['connect_dict'][comp_name][type_name]
                        self.registerCompTopic(frame_name, comp_name, topic)
               


            ##################
            # Saved Fixed if Changed
            if navposes_fixed_dict != self.navposes_fixed_dict:
                if self.node_if is not None:
                    self.node_if.set_param('navposes_fixed_dict',self.navposes_fixed_dict)
                    self.node_if.save_config()

            ##################
            # Add to save_data_if
            if self.save_data_if is not None:
                self.save_data_if.register_data_product(frame_name)
                if frame_name not in self.data_products_list:
                    self.data_products_list.append(frame_name)
            if do_updates == True:
                self.updateNavposesData()




    def renameNavpose(self, old_name, new_name):
        if old_name == self.NAVPOSE_BASE_FRAME:
            self.msg_if.pub_info("Can't rename base frame")
            return
        if old_name not in self.navposes_settings_dict.keys():
            self.msg_if.pub_info("Frame not found for rename: " + str(old_name))
            return
        if new_name in self.navposes_settings_dict.keys():
            self.msg_if.pub_info("Rename target already exists: " + str(new_name))
            return
        with self.navposes_settings_dict_lock:
            init_dict_entry = copy.deepcopy(self.navposes_settings_dict[old_name])
        with self.navposes_fixed_dict_lock:
            if old_name in self.navposes_fixed_dict.keys():
                self.navposes_fixed_dict[new_name] = copy.deepcopy(self.navposes_fixed_dict[old_name])
        self.addNavpose(new_name, init_dict_entry=init_dict_entry, do_updates=False)
        self.removeNavpose(old_name)
        self.updateNavposesData()

    def removeNavpose(self, frame_name):
        if frame_name == self.NAVPOSE_BASE_FRAME:
            self.msg_if.pub_info("Can't Remove Base Frame: " + str(frame_name))
        elif frame_name not in self.navposes_settings_dict.keys():
            self.msg_if.pub_info("NavPose entry does not exist for: " + str(frame_name))
        else:


            # Unregister Register frame topics if set
            topics = list(self.navpose_subs_dict.keys())
            for comp_name in self.BLANK_CONNECT_DICT.keys():
                for topic in topics:
                    try:
                        self.unregisterCompTopic(frame_name, comp_name, topic)
                    except Exception as e:
                        self.msg_if.pub_warn("Failed to unregister topic for frame: " + str(frame_name) + ' : ' + str(comp_name) + ' : ' + str(topic) + ' : ' + str(e))


            # Remove from info dict
            if self.save_data_if is not None:
                self.save_data_if.unregister_data_product(frame_name)
                if frame_name in self.data_products_list:
                    self.data_products_list.remove(frame_name)
            with self.navposes_settings_dict_lock:
                self.navposes_settings_dict.pop(frame_name, None)
            nepi_sdk.sleep(1)

            # Remove publishers
            self.navposes_pubs_dict_lock.acquire()
            if frame_name in self.navposes_pubs_dict:
                try:
                    self.navposes_pubs_dict[frame_name].unregister_pubs()
                    nepi_sdk.sleep(1)
                except Exception as e:
                    self.msg_if.pub_warn("Failed to unregister pubs for: " + str(frame_name) + ' : ' + str(e))
                del self.navposes_pubs_dict[frame_name]
            self.navposes_pubs_dict_lock.release()

            # Remove all per-frame runtime dicts, each under the lock its readers
            # copy it with. The states and times dicts are copied under the
            # settings lock (updateNavposesData).
            with self.navposes_update_dict_lock:
                self.navposes_update_dict.pop(frame_name, None)
            with self.navposes_init_dict_lock:
                self.navposes_init_dict.pop(frame_name, None)
            with self.navposes_offset_dict_lock:
                self.navposes_offset_dict.pop(frame_name, None)
            with self.navposes_reset_dict_lock:
                self.navposes_reset_dict.pop(frame_name, None)

            with self.navposes_settings_dict_lock:
                for frame_dict in [self.navposes_init_states_dict, self.navposes_init_times_dict,
                                   self.navposes_update_states_dict, self.navposes_update_times_dict,
                                   self.navposes_offset_states_dict, self.navposes_offset_times_dict,
                                   self.navposes_reset_states_dict, self.navposes_reset_times_dict,
                                   self.navposes_source_states_dict, self.navposes_source_times_dict]:
                    frame_dict.pop(frame_name, None)

            with self.navposes_solution_dict_lock:
                self.navposes_solution_dict.pop(frame_name, None)
            with self.navposes_fixed_dict_lock:
                self.navposes_fixed_dict.pop(frame_name, None)
            self.navposes_pub_times_dict.pop(frame_name, None)

            self.updateNavposesData()






    #######################
    ### Node Methods


           
    def setFrameNav(self,frame_name):
        self.frame_nav = frame_name
        self.publish_status()
        self.updateNavposesData()
        if self.node_if is not None:
            self.node_if.set_param('frame_nav',frame_name)
            self.node_if.save_config()

    def setFrameAlt(self,frame_name):
        self.frame_alt = frame_name
        self.publish_status()
        self.updateNavposesData()
        if self.node_if is not None:
            self.node_if.set_param('frame_alt',frame_name)
            self.node_if.save_config()

    def setFrameDepth(self,frame_name):
        self.frame_depth = frame_name
        self.publish_status()
        self.updateNavposesData()
        if self.node_if is not None:
            self.node_if.set_param('frame_depth',frame_name)
            self.node_if.save_config()
     
    def resetFrameNavpose(self, frame_name):
        if frame_name in self.navposes_settings_dict.keys():

            # A new frame adds keys to these dicts, so each is written under the
            # lock its readers copy it with (the states and times dicts under the
            # settings lock, as in removeNavpose)
            with self.navposes_settings_dict_lock:
                self.navposes_init_states_dict[frame_name] = copy.deepcopy(self.BLANK_STATES_DICT)
                self.navposes_init_times_dict[frame_name] = copy.deepcopy(self.BLANK_TIMES_DICT)
                self.navposes_update_states_dict[frame_name] = copy.deepcopy(self.BLANK_STATES_DICT)
                self.navposes_update_times_dict[frame_name] = copy.deepcopy(self.BLANK_TIMES_DICT)
                self.navposes_offset_states_dict[frame_name] = copy.deepcopy(self.BLANK_STATES_DICT)
                self.navposes_offset_times_dict[frame_name] = copy.deepcopy(self.BLANK_TIMES_DICT)
                self.navposes_reset_states_dict[frame_name] = copy.deepcopy(self.BLANK_STATES_DICT)
                self.navposes_reset_times_dict[frame_name] = copy.deepcopy(self.BLANK_TIMES_DICT)

            with self.navposes_init_dict_lock:
                self.navposes_init_dict[frame_name] = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
            with self.navposes_update_dict_lock:
                self.navposes_update_dict[frame_name] = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
            with self.navposes_offset_dict_lock:
                self.navposes_offset_dict[frame_name] = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
            with self.navposes_reset_dict_lock:
                self.navposes_reset_dict[frame_name] = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
            with self.navposes_solution_dict_lock:
                self.navposes_solution_dict[frame_name] = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
            self.publish_status()
            self.updateNavposesData()
        else:
            self.publish_status()


    def setFrameApplyTransforms(self,frame_name, enabled):
        if frame_name in self.navposes_settings_dict.keys():
            self.msg_if.pub_info("Setting apply transforms for: " + str(frame_name) + ' : ' + str(enabled))
            self.navposes_settings_dict[frame_name]['apply_transforms'] = enabled
            self.publish_status()
            enabled = self.navposes_settings_dict[frame_name]['apply_transforms']
            self.msg_if.pub_info("Updated apply transforms for: " + str(frame_name) + ' : ' + str(enabled))
            
            self.updateNavposesData()
            enabled = self.navposes_settings_dict[frame_name]['apply_transforms']
            self.msg_if.pub_info("Saving apply transforms for: " + str(frame_name) + ' : ' + str(enabled))
            if self.node_if is not None:
                self.node_if.set_param('navposes_settings_dict',self.navposes_settings_dict)
                self.node_if.save_config()
        else:
            self.publish_status()


    def setFrameDescription(self,frame_name, desc):
        if frame_name in self.navposes_settings_dict.keys():
            self.navposes_settings_dict[frame_name]['description'] = desc
            self.publish_status()
            self.updateNavposesData()
            if self.node_if is not None:
                self.node_if.set_param('navposes_settings_dict',self.navposes_settings_dict)
                self.node_if.save_config()
        else:
            self.publish_status()



    def setFramePublishRate(self, frame_name, rate):
        min = self.MIN_PUB_RATE
        max = self.MAX_PUB_RATE
        if rate < min:
            rate = min
        if rate > max:
            rate = max
        if frame_name in self.navposes_settings_dict.keys():
            self.navposes_settings_dict[frame_name]['max_pub_rate'] = rate
            self.publish_status()
            self.updateNavposesData()
            if self.node_if is not None:
                self.node_if.set_param('navposes_settings_dict',self.navposes_settings_dict)
                self.node_if.save_config()
        else:
            self.publish_status()


    def setFrameCompTopic(self, frame_name, comp_name, type_name, topic):
        if frame_name in self.navposes_settings_dict.keys():
            avail_topics_dict = copy.deepcopy(self.avail_topics_dict)
            if comp_name in self.navposes_settings_dict[frame_name]['connect_dict'].keys() and (type_name == 'init' or type_name == 'update' or type_name == 'offset' or type_name == 'reset'):


                cur_init_topic = self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['init_topic']
                cur_update_topic = self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['update_topic']
                cur_offset_topic = self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['offset_topic']
                cur_reset_topic = self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['reset_topic']


                if type_name == 'init':
                    if (topic == 'None' or topic == '' or topic == 'Fixed') or ( cur_init_topic != topic and cur_update_topic != topic and cur_offset_topic != topic  and cur_reset_topic != topic):

                        self.unregisterCompTopic(frame_name, comp_name, cur_init_topic)
                        self.resetFrameNavpose(frame_name)

                        ## Update Connect Dict
                        if topic == 'Fixed':
                            self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['init_connected'] = True
                            self.navposes_init_states_dict[frame_name][comp_name] = True
                            self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['init_topic'] = 'Fixed'

                        elif topic == 'None' or topic == '':
                            self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['init_connected'] = False
                            self.navposes_init_states_dict[frame_name][comp_name] = None
                            self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['init_topic'] = 'None'
                        elif comp_name in avail_topics_dict.keys():
                            if topic in avail_topics_dict[comp_name]['topics']:
                                self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['init_connected'] = False
                                self.navposes_init_states_dict[frame_name][comp_name] = False
                                self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['init_topic'] = topic

                                self.msg_if.pub_debug("Calling Register Comp Topic: " + str(topic))
                                self.registerCompTopic(frame_name, comp_name, topic)
                                self.msg_if.pub_debug("Calling Subscibe Comp Topic: " + str(topic))
                                self.subscribeTopic(topic)

                elif type_name == 'update':

                    if (topic == 'None' or topic == '') or ( cur_init_topic != topic and cur_update_topic != topic and cur_offset_topic != topic  and cur_reset_topic != topic):
                        self.msg_if.pub_debug("Calling Unregister Comp Topic: " + str(topic))
                        self.unregisterCompTopic(frame_name, comp_name, cur_update_topic)
                        self.resetFrameNavpose(frame_name)

                        if topic == 'None' or topic == '':
                            self.navposes_update_states_dict[frame_name][comp_name] = None
                            self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['update_topic'] = 'None'
                        elif comp_name in avail_topics_dict.keys():
                            if topic in avail_topics_dict[comp_name]['topics']:
                                self.navposes_update_states_dict[frame_name][comp_name] = False
                                self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['update_topic'] = topic

                                self.msg_if.pub_debug("Calling Register Comp Topic: " + str(topic))
                                self.registerCompTopic(frame_name, comp_name, topic)
                                self.msg_if.pub_debug("Calling Subscibe Comp Topic: " + str(topic))
                                self.subscribeTopic(topic)

                elif type_name == 'offset':

                    if (topic == 'None' or topic == '') or ( cur_init_topic != topic and cur_update_topic != topic and cur_offset_topic != topic  and cur_reset_topic != topic):
                        self.unregisterCompTopic(frame_name, comp_name, cur_offset_topic)
                        self.resetFrameNavpose(frame_name)

                        if topic == 'None' or topic == '':
                            self.navposes_offset_states_dict[frame_name][comp_name] = None
                            self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['offset_topic'] = 'None'
                        elif comp_name in avail_topics_dict.keys():
                            if topic in avail_topics_dict[comp_name]['topics']:
                                self.navposes_offset_states_dict[frame_name][comp_name] = False
                                self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['offset_topic'] = topic

                                self.msg_if.pub_debug("Calling Register Comp Topic: " + str(topic))
                                self.registerCompTopic(frame_name, comp_name, topic)
                                self.msg_if.pub_debug("Calling Subscibe Comp Topic: " + str(topic))
                                self.subscribeTopic(topic)


                elif type_name == 'reset':

                    if (topic == 'None' or topic == '') or ( cur_init_topic != topic and cur_update_topic != topic and cur_offset_topic != topic  and cur_reset_topic != topic):
                        self.unregisterCompTopic(frame_name, comp_name, cur_reset_topic)
                        self.resetFrameNavpose(frame_name)

                        if topic == 'None' or topic == '':
                            self.navposes_reset_states_dict[frame_name][comp_name] = None
                            self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['reset_topic'] = 'None'
                        elif comp_name in avail_topics_dict.keys():
                            if topic in avail_topics_dict[comp_name]['topics']:
                                self.navposes_reset_states_dict[frame_name][comp_name] = False
                                self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['reset_topic'] = topic
                                self.msg_if.pub_debug("Calling Register Comp Topic: " + str(topic))
                                self.registerCompTopic(frame_name, comp_name, topic)
                                self.msg_if.pub_debug("Calling Subscibe Comp Topic: " + str(topic))
                                self.subscribeTopic(topic)


                self.publish_status()
                self.updateNavposesData()
                if self.node_if is not None:
                    self.node_if.set_param('navposes_settings_dict',self.navposes_settings_dict)
                    self.node_if.save_config()
        else:
            self.publish_status()

    def clearFrameCompTopic(self,frame_name, comp_name, type_name):
        self.setFrameCompTopic(frame_name, comp_name, type_name, 'None')


    def setFrameCompTransform(self, frame_name, comp_name, type_name, transform_dict):
        frame_names = []
        comp_names = []
        type_names = []
        if self.sync_transforms == False:
            frame_names = [frame_name]
            comp_names = [comp_name]
            type_names = [type_name]
        else:
            source_topic = ''
            if frame_name in self.navposes_settings_dict.keys():
                if comp_name in self.navposes_settings_dict[fname]['connect_dict'].keys():
                    if type_name == 'init':
                        source_topic = self.navposes_settings_dict[fname]['connect_dict'][cname]['init_topic']
                    elif type_name == 'update':
                        source_topic = self.navposes_settings_dict[fname]['connect_dict'][cname]['update_topic']
                    elif type_name == 'offset':
                        source_topic = self.navposes_settings_dict[fname]['connect_dict'][cname]['offset_topic']
                    elif type_name == 'reset':
                        source_topic = self.navposes_settings_dict[fname]['connect_dict'][cname]['reset_topic']
            if source_topic != '':
                for fname in self.navposes_settings_dict.keys():
                    for cname in self.navposes_settings_dict[fname]['connect_dict'].keys():
                        for topic_name in self.NAVPOSE_COMPONENT_TOPICS:
                            if topic_name in self.navposes_settings_dict[fname]['connect_dict'][cname].keys():
                                ctopic = self.navposes_settings_dict[fname]['connect_dict'][cname][topic_name]
                                if ctopic == source_topic:
                                    tname = topic_name.replace('_topic','')
                                    frame_names.append(fname)
                                    comp_names.append(cname)
                                    type_names.append(tname)

        for i, fname in enumerate(frame_names):
            if fname in self.navposes_settings_dict.keys():
                cname = comp_names[i]
                tname = type_names[i]
                if tname == 'init':
                    self.navposes_settings_dict[fname]['connect_dict'][cname]['init_transform'] = transform_dict
                elif tname == 'update':
                    self.navposes_settings_dict[fname]['connect_dict'][cname]['update_transform'] = transform_dict
                elif tname == 'offset':
                    self.navposes_settings_dict[fname]['connect_dict'][cname]['offset_transform'] = transform_dict
                elif tname == 'reset':
                    self.navposes_settings_dict[fname]['connect_dict'][cname]['reset_transform'] = transform_dict
        self.updateNavposesData()
        if self.node_if is not None:
            self.node_if.set_param('navposes_settings_dict',self.navposes_settings_dict)
            self.node_if.save_config()


    def clearFrameCompTransform(self,frame_name, comp_name, type_name):
        transform_dict = copy.deepcopy(self.ZERO_TRANSFORM_DICT)
        self.setFrameCompTransform(frame_name, comp_name, type_name, transform_dict)





    def setFrameCompOption(self,frame_name, comp_name, type_name, option):
        if frame_name in self.navposes_settings_dict.keys():
            if comp_name in self.navposes_settings_dict[frame_name]['connect_dict'].keys():
                if type_name == 'init':
                    options = self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['init_options']
                    if option in options:
                        self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['init_option'] = option
                elif type_name == 'update':
                    options = self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['offset_options']
                    if option in options:
                        self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['offset_option'] = option
                elif type_name == 'offset':
                    options = self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['offset_options']
                    if option in options:
                        self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['offset_option'] = option
                elif type_name == 'reset':
                    options = self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['reset_options']
                    if option in options:
                        self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['reset_option'] = option
                self.publish_status()
                self.updateNavposesData()
                if self.node_if is not None:
                    self.node_if.set_param('navposes_settings_dict',self.navposes_settings_dict)
                    self.node_if.save_config()
        else:
            self.publish_status()

    def resetFrameCompInittate(self,frame_name, comp_name):
        if frame_name in self.navposes_init_states_dict.keys():
            if comp_name in self.navposes_init_states_dict[frame_name].keys():
                if self.navposes_init_states_dict[frame_name][comp_name] == True:
                    self.navposes_init_states_dict[frame_name][comp_name] = False
                self.publish_status()
                self.updateNavposesData()
        else:
            self.publish_status()





    def setFrameCompInitTimedSec(self,frame_name, comp_name, delay):
        if frame_name in self.navposes_settings_dict.keys():
            if comp_name in self.navposes_settings_dict[frame_name]['connect_dict'].keys():
                if delay < 0.1:
                    delay = 0.1
                self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['init_timed_sec'] = delay
                self.publish_status()
                self.updateNavposesData()
                if self.node_if is not None:
                    self.node_if.set_param('navposes_settings_dict',self.navposes_settings_dict)
                    self.node_if.save_config()
        else:
            self.publish_status()



    def setFrameCompUpdateResetsOnCrossing(self, frame_name, comp_name, enabled):
        if frame_name in self.navposes_settings_dict.keys():
            if comp_name in self.navposes_settings_dict[frame_name]['connect_dict'].keys():
                self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['resets_on_crossing'] = enabled
                self.publish_status()
                self.updateNavposesData()
                if self.node_if is not None:
                    self.node_if.set_param('navposes_settings_dict',self.navposes_settings_dict)
                    self.node_if.save_config()
        else:
            self.publish_status()

    def setFrameCompUpdateResetsCrossing(self, frame_name, comp_name, crossing):
        if frame_name in self.navposes_settings_dict.keys():
            if comp_name in self.navposes_settings_dict[frame_name]['connect_dict'].keys():
                self.navposes_settings_dict[frame_name]['connect_dict'][comp_name]['resets_crossing'] = crossing
                self.publish_status()
                self.updateNavposesData()
                if self.node_if is not None:
                    self.node_if.set_param('navposes_settings_dict',self.navposes_settings_dict)
                    self.node_if.save_config()
        else:
            self.publish_status()
    ###############################################
 

    def setFrameFixedNavPose(self, frame_name, navpose_dict = None):
        if navpose_dict is None:
            navpose_dict = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
        if frame_name in self.navposes_settings_dict.keys():
            with self.navposes_fixed_dict_lock:
                self.navposes_fixed_dict[frame_name] = navpose_dict
                navposes_fixed_now = copy.deepcopy(self.navposes_fixed_dict)
            self.publish_status()
            if self.node_if is not None:
                self.node_if.set_param('navposes_fixed_dict',navposes_fixed_now)
                self.node_if.save_config()


    def clearFrameFixedNavPose(self, frame_name):
        self.setFrameFixedNavPose(frame_name)



    def get_navpose_dict(self, frame_name):
        # Looked up under the lock: a frame deleted between a check and the read
        # would raise with the lock held and stall the publish loop for good
        with self.navposes_solution_dict_lock:
            navpose_dict = copy.deepcopy(self.navposes_solution_dict.get(frame_name, None))
        return navpose_dict

    def get_navposes_dict(self):
        return self.navposes_solution_dict        



    #######################
    # Private Members
    #######################

    def _systemStatusCb(self,msg):
        self.active_nodes = msg.active_nodes
        self.active_topics = msg.active_topics
        self.active_topic_types = msg.active_topic_types
        self.active_services = msg.active_services

    def _navposeCapsQueryHandler(self,req):
        return self.caps_response

    def _navposesDataQueryHandler(self,req):
        self.navposes_solution_dict_lock.acquire()
        navposes_solution_dict = copy.deepcopy(self.navposes_solution_dict)
        self.navposes_solution_dict_lock.release()
        response = NavPosesQueryResponse()
        response.navpose_frames = list(navposes_solution_dict.keys())
        navpose_frames_data = []
        for frame_name in navposes_solution_dict.keys():
            navpose_dict = navposes_solution_dict[frame_name]
            navpose_msg = nepi_nav.convert_navpose_dict2msg(navpose_dict) 
            navpose_frames_data.append(navpose_msg)
        response.navpose_frames_data = navpose_frames_data
        return response


    def _updateConnectionsCb(self, timer):
        try:
            self._updateConnectionsWork()
        except Exception as e:
            self.msg_if.pub_warn("Failed to update navpose connections: " + str(e), throttle_s = 10)
        nepi_sdk.start_timer_process(1.0, self._updateConnectionsCb, oneshot = True)

    def _updateConnectionsWork(self):
        avail_topics = list(self.avail_topics_dict['all_topics_dict'].keys())
        registered_topics = copy.deepcopy(self.navpose_subs_registered)
        connecting_topics = copy.deepcopy(self.navpose_subs_connecting)
        connected_topics = copy.deepcopy(self.navpose_subs_connected)
        pub_status = False

        # First Purge Connections if Needed
        purge_list = []
        for topic in (connecting_topics + connected_topics):
            if topic not in avail_topics:
                if topic not in purge_list:
                    purge_list.append(topic)
            if topic not in registered_topics:
                if topic not in purge_list:
                    purge_list.append(topic)
        for topic in purge_list:
            self.unsubscribeTopic(topic)
            pub_status = True


        # Subscribe Topics if Needed
        for topic in registered_topics:
            if topic not in (connecting_topics + connected_topics):
                if topic in avail_topics:
                    self.subscribeTopic(topic)
                    pub_status = True
        
        if pub_status == True:
            self.publish_status()


    def _updateAvailTopicsCb(self,timer):
        try:
            self._updateAvailTopicsWork()
        except Exception as e:
            self.msg_if.pub_warn("Failed to update available navpose topics: " + str(e), throttle_s = 10)
        nepi_sdk.start_timer_process(5.0, self._updateAvailTopicsCb, oneshot = True)

    def _updateAvailTopicsWork(self):
        last_dict = copy.deepcopy(self.avail_topics_dict)
        all_topics_dict = dict()
        # Query fresh topic list directly from ROS master rather than using the cached
        # active_topics from system status, which may be stale or incomplete.
        [cur_topics, cur_types] = nepi_sdk.get_topics_data_list()
        for comp_name in nepi_nav.NAVPOSE_MSG_DICT.keys():
            [topic_list,msg_list] = nepi_nav.get_navpose_comp_publisher_namespaces(comp_name,cur_topics,cur_types)
            for i, topic in enumerate(topic_list):
                all_topics_dict[topic] = msg_list[i]
            self.avail_topics_dict[comp_name]['topics'] = copy.deepcopy(topic_list)
            self.avail_topics_dict[comp_name]['msgs'] = copy.deepcopy(msg_list)


        self.avail_topics_dict['all_topics_dict'] = all_topics_dict
        if self.avail_topics_dict != last_dict:
            self.publish_status()

    def _setSyncTransformsCb(self,msg):
        enabled = msg.data
        self.sync_transforms = enabled
        self.publish_status()
        if self.node_if is not None:
            self.node_if.set_param('sync_transforms',self.sync_transforms)
            self.node_if.save_config()


    def _setNavPosesPubRateCb(self,msg):
        rate = msg.data
        self.setNavPosesPubRate(rate)


    def _setFrameNavCb(self,msg):
        self.setFrameNav(msg.data) 

    def _setFrameAltCb(self,msg):
        self.setFrameAlt(msg.data) 

    def _setFrameDepthCb(self,msg):
        self.setFrameDepth(msg.data) 

    def _addFrameCb(self,msg):
        frame_name = msg.name
        desc = msg.value
        self.addNavpose(frame_name, description = desc) 
    

    def _copyFrameCb(self,msg):
        frame_name = msg.name
        source = msg.value
        self.navposes_settings_dict_lock.acquire()
        navposes_settings_dict = copy.deepcopy(self.navposes_settings_dict)
        self.navposes_settings_dict_lock.release()
        if source in navposes_settings_dict.keys():
            info_dict_entry = navposes_settings_dict[source]
            self.addNavpose(frame_name, init_dict_entry = info_dict_entry)


    def _deleteFrameCb(self,msg):
        frame_name = msg.data
        self.removeNavpose(frame_name)

    def _resetFrameCb(self,msg):
        frame_name = msg.data
        self.addNavpose(frame_name, reset = True) 

    def _resetFrameNavposeCb(self,msg):
        frame_name = msg.data
        self.resetFrameNavpose(frame_name)

    def _renameFrameCb(self, msg):
        old_name = msg.name
        new_name = msg.value
        self.renameNavpose(old_name, new_name)

    def _setFramePublishRateCb(self,msg):
        frame_name = msg.name
        value = msg.value
        self.setFramePublishRate(frame_name, value)
       
    def _setFrameApplyTransformsCb(self,msg):
        self.msg_if.pub_info("Got apply transforms msg: " + str(msg))
        frame_name = msg.name
        enabled = msg.value
        self.setFrameApplyTransforms(frame_name, enabled)


    def _setFrameDescriptionCb(self,msg):
        frame_name = msg.name
        value = msg.value
        self.setFrameDescription(frame_name, value)


    def _setFrameCompTopicCb(self,msg):
        frame_name = msg.name
        comp_name = msg.name2
        type_name = msg.name3
        topic = msg.value
        self.setFrameCompTopic(frame_name, comp_name, type_name, topic)
       
    def _setFrameCompTransformCb(self,msg):
        frame_name = msg.name
        comp_name = msg.name2
        type_name = msg.name3
        transform_dict = nepi_nav.check_transform_dict(nepi_sdk.convert_msg2dict(msg.transform))
        self.setFrameCompTransform(frame_name, comp_name, type_name, transform_dict)

    def _clearFrameCompTransformCb(self,msg):
        frame_name = msg.name
        comp_name = msg.name2
        type_name = msg.name3
        transform_dict = copy.deepcopy(self.ZERO_TRANSFORM_DICT)
        self.setFrameCompTransform(frame_name, comp_name, type_name, transform_dict)

    def _setFrameCompOptionCb(self,msg):
        frame_name = msg.name
        comp_name = msg.name2
        type_name = msg.name3
        option = msg.value
        self.setFrameCompOption(frame_name, comp_name, type_name, option)

    def _resetFrameCompInittateCb(self,msg):
        frame_name = msg.name
        comp_name = msg.name2
        self.resetFrameCompInittate(frame_name, comp_name)


    def _setFrameCompInitTimedSecCb(self,msg):
        frame_name = msg.name
        comp_name = msg.name2
        delay = msg.value
        self.setFrameCompInitTimedSec(frame_name, comp_name, delay)


    def _setFrameCompUpdateResetsOnCrossingCb(self,msg):
        frame_name = msg.name
        comp_name = msg.name2
        enabled = msg.value
        self.setFrameCompUpdateResetsOnCrossing(frame_name, comp_name, enabled)

    def _setFrameCompUpdateResetsCrossingCb(self,msg):
        frame_name = msg.name
        comp_name = msg.name2
        crossing = msg.value
        self.setFrameCompUpdateResetsCrossing(frame_name, comp_name, crossing)

    def  _setFrameFixedNavPoseCb(self,msg):
        frame_name = msg.name
        navpose_dict = nepi_nav.convert_navpose_msg2dict(msg.navpose)
        if navpose_dict is not None:
            self.setFrameFixedNavPose(frame_name, navpose_dict)
       
    def _clearFrameFixedNavPoseCb(self,msg):
        frame_name = msg.data
        self.clearFrameFixedNavPose(frame_name)




    def _compSubCb(self, msg, args):
        topic = args
        #self.msg_if.pub_debug("Comp Sub Topic got msg: " + str(topic) + ' with message ' + str(msg))
        if topic not in self.navpose_subs_connected:
            self.navpose_subs_connected.append(topic)

        try:
            self.navpose_subs_connecting.remove(topic)
        except:
            pass

        if topic not in self.navpose_subs_dict.keys():
            self.msg_if.pub_debug("Comp Sub Topic check in subs_dict: " + str(topic) + ' with message ' + str(self.navpose_subs_dict.keys()))
        else:
            with self.navposes_settings_dict_lock:
                navposes_settings_dict = copy.deepcopy(self.navposes_settings_dict)
            frame_names = list(self.navpose_subs_dict[topic]['subs_dict'].keys())
            #self.msg_if.pub_debug("Comp Sub Topic : " + str(topic) + ' got frame_names ' + str(frame_names))
            for frame_name in frame_names:
                if frame_name == 'None':
                    continue
                if frame_name != 'None' and frame_name in navposes_settings_dict.keys():
                    comp_names = self.navpose_subs_dict[topic]['subs_dict'][frame_name]
                    for comp_name in comp_names:
                        cur_init_topic = navposes_settings_dict[frame_name]['connect_dict'][comp_name]['init_topic']
                        cur_update_topic = navposes_settings_dict[frame_name]['connect_dict'][comp_name]['update_topic']
                        cur_offset_topic = navposes_settings_dict[frame_name]['connect_dict'][comp_name]['offset_topic']
                        cur_reset_topic = navposes_settings_dict[frame_name]['connect_dict'][comp_name]['reset_topic']

                        navpose_source_dict = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
                        #self.msg_if.pub_warn("Processing NavPose Source", data = [comp_name], throttle_s = 5.0)
                        navpose_source_dict = nepi_nav.update_navpose_dict_from_msg(comp_name, navpose_source_dict, msg)
                        last_navpose_source_dict = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
                        if topic in self.navposes_source_dict.keys():
                            self.navposes_source_dict_lock.acquire()
                            last_navpose_source_dict = copy.deepcopy(self.navposes_source_dict[topic])
                            self.navposes_source_dict_lock.release()

                        self.navposes_source_dict_lock.acquire()
                        self.navposes_source_dict[topic] = copy.deepcopy(navpose_source_dict)
                        self.navposes_source_dict_lock.release()


                        self.navposes_init_dict_lock.acquire()
                        navposes_init_dict = copy.deepcopy(self.navposes_init_dict)
                        self.navposes_init_dict_lock.release()
                    
                    
                        self.navposes_update_dict_lock.acquire()
                        navposes_update_dict = copy.deepcopy(self.navposes_update_dict)
                        self.navposes_update_dict_lock.release()    

                        self.navposes_offset_dict_lock.acquire()
                        navposes_offset_dict = copy.deepcopy(self.navposes_offset_dict)
                        self.navposes_offset_dict_lock.release() 

                        self.navposes_reset_dict_lock.acquire()
                        navposes_reset_dict = copy.deepcopy(self.navposes_reset_dict)
                        self.navposes_reset_dict_lock.release()    

                        if 'apply_transforms' not in navposes_settings_dict[frame_name].keys():
                            apply_transforms = True
                        else:
                            apply_transforms = navposes_settings_dict[frame_name]['apply_transforms']
                        ####################
                        if cur_init_topic == topic:
                            type_name = 'init'

                            init_option = navposes_settings_dict[frame_name]['connect_dict'][comp_name]['init_option']

                            navpose_init_dict = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
                            if frame_name in navposes_init_dict.keys():
                                navpose_init_dict = copy.deepcopy(navposes_init_dict[frame_name])                            

                            init_state = True
                            if frame_name in self.navposes_init_states_dict.keys():
                                if comp_name in self.navposes_init_states_dict[frame_name].keys():
                                    init_state = self.navposes_init_states_dict[frame_name][comp_name]
                            
                            last_time = 0.0
                            if frame_name in self.navposes_init_times_dict.keys():
                                if comp_name in self.navposes_init_times_dict[frame_name].keys():
                                    times_dict = self.navposes_init_times_dict[frame_name][comp_name]
                                    last_time = times_dict['last_time']         
                            cur_time = nepi_utils.get_time()
                            timer = cur_time - last_time
                            delay = navposes_settings_dict[frame_name]['connect_dict'][comp_name]['init_timed_sec']

                            should_init = (init_option == 'ALLWAYS') or (init_option == 'ONCE' and init_state != True) or (init_option == 'TIMED' and timer > delay)

                            if should_init == True:
                                transform_dict = None
                                if apply_transforms == True and comp_name != 'pan_tilt':
                                    transform_dict = navposes_settings_dict[frame_name]['connect_dict'][comp_name][type_name + '_transform']
            


                                #self.msg_if.pub_warn("Processing NavPose Init using transform", data = [comp_name,transform_dict], throttle_s = 5.0)

                                navpose_init_dict = nepi_nav.update_navpose_dict_from_msg(comp_name, navpose_init_dict, msg, 
                                                                                          transform_dict=transform_dict)

                                self.navposes_init_dict_lock.acquire()
                                self.navposes_init_dict[frame_name] = navpose_init_dict
                                self.navposes_init_dict_lock.release()

                                last_time = self.navposes_init_times_dict[frame_name][comp_name]['last_time']
                                cur_time = nepi_utils.get_time()
                                times = self.navposes_init_times_dict[frame_name][comp_name]['times']
                                times.pop(0)  # Remove first element
                                times.append(cur_time - last_time)  # Add new time difference
                                self.navposes_init_times_dict[frame_name][comp_name]['times'] = times  # Assign back to dict
                                self.navposes_init_times_dict[frame_name][comp_name]['last_time'] = cur_time

                                self.navposes_init_states_dict[frame_name][comp_name] = True



                        ####################
                        if cur_update_topic == topic:

                            type_name = 'update'
                            transform_dict = None
                            if apply_transforms == True and comp_name != 'pan_tilt':
                                transform_dict = navposes_settings_dict[frame_name]['connect_dict'][comp_name][type_name + '_transform']

                            navpose_update_dict = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
                            if frame_name in navposes_update_dict.keys():
                                navpose_update_dict = navposes_update_dict[frame_name]

                            #self.msg_if.pub_warn("Processing NavPose Update using transform", data = [comp_name], throttle_s = 5.0)
                            navpose_update_dict = nepi_nav.update_navpose_dict_from_msg(comp_name, navpose_update_dict, msg, 
                                                                                        transform_dict=transform_dict)
                            #self.msg_if.pub_warn("Got Update Dict", data = [comp_name,navpose_update_dict], throttle_s = 5.0)
                            self.navposes_update_dict_lock.acquire()
                            self.navposes_update_dict[frame_name] = navpose_update_dict
                            self.navposes_update_dict_lock.release()
                            
                            last_time = self.navposes_update_times_dict[frame_name][comp_name]['last_time']
                            cur_time = nepi_utils.get_time()
                            times = self.navposes_update_times_dict[frame_name][comp_name]['times']
                            times.pop(0)  # Remove first element
                            times.append(cur_time - last_time)  # Add new time difference
                            self.navposes_update_times_dict[frame_name][comp_name]['times'] = times  # Assign back to dict
                            self.navposes_update_times_dict[frame_name][comp_name]['last_time'] = cur_time

                            self.navposes_update_states_dict[frame_name][comp_name] = True


                        ####################
                        if cur_offset_topic == topic:

                            type_name = 'offset'
                            transform_dict = None
                            if apply_transforms == True and comp_name != 'pan_tilt':
                                transform_dict = navposes_settings_dict[frame_name]['connect_dict'][comp_name][type_name + '_transform']


                            navpose_offset_dict = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
                            if frame_name in navposes_offset_dict.keys():
                                navpose_offset_dict = copy.deepcopy(navposes_offset_dict[frame_name])
                            #self.msg_if.pub_warn("Processing NavPose Offset using transform", data = [comp_name,transform_dict], throttle_s = 5.0)
                            navpose_offset_dict = nepi_nav.update_navpose_dict_from_msg(comp_name, navpose_offset_dict, msg, 
                                                                                        transform_dict=transform_dict)


                            self.navposes_offset_dict_lock.acquire()
                            self.navposes_offset_dict[frame_name] = navpose_offset_dict
                            self.navposes_offset_dict_lock.release()

                            last_time = self.navposes_offset_times_dict[frame_name][comp_name]['last_time']
                            cur_time = nepi_utils.get_time()
                            times = self.navposes_offset_times_dict[frame_name][comp_name]['times']
                            times.pop(0)  # Remove first element
                            times.append(cur_time - last_time)  # Add new time difference
                            self.navposes_offset_times_dict[frame_name][comp_name]['times'] = times  # Assign back to dict
                            self.navposes_offset_times_dict[frame_name][comp_name]['last_time'] = cur_time

                            self.navposes_offset_states_dict[frame_name][comp_name] = True
                            #self.msg_if.pub_debug("navpose_offset_dict: " + str(navpose_offset_dict))

                        ####################
                        # self.msg_if.pub_debug("Current Reset Topic: " + str(cur_reset_topic))
                        # self.msg_if.pub_debug("Current Source Topic: " + str(topic))
                        if cur_reset_topic == topic:
                            #self.msg_if.pub_debug("Processing Reset Topic: " + str(topic))

                            type_name = 'reset'

                            transform_dict = copy.deepcopy(nepi_nav.BLANK_TRANSFORM_DICT)
                            # pt_transform_dict = None
                            # if apply_transforms == True:
                            #     transform_dict = navposes_settings_dict[frame_name]['connect_dict'][comp_name][type_name + '_transform']
                            #     pt_transform_dict = navposes_settings_dict[frame_name]['connect_dict']['pan_tilt'][type_name + '_transform']
                            #     if comp_name == 'pan_tilt':
                            #         transform_dict = None

                            # self.msg_if.pub_debug("Got reset source dict now last: " + str([navpose_source_dict['has_orientation'],navpose_source_dict['pitch_deg'],
                            #                                                         last_navpose_source_dict['has_orientation'],last_navpose_source_dict['pitch_deg']]))
                            new_source_dict = nepi_nav.transform_navpose_dict(navpose_source_dict,transform_dict)
                            last_source_dict = nepi_nav.transform_navpose_dict(last_navpose_source_dict,transform_dict)
                            # self.msg_if.pub_debug("Got reset source dict new last: " + str([new_source_dict['has_orientation'],new_source_dict['pitch_deg'],
                            #                                                         last_source_dict['has_orientation'],last_source_dict['pitch_deg']]))


                            navpose_update_dict = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
                            if frame_name in navposes_update_dict.keys():
                                navpose_update_dict = copy.deepcopy(navposes_update_dict[frame_name])

                            navpose_reset_dict = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
                            if frame_name in navposes_reset_dict.keys():
                                navpose_reset_dict = copy.deepcopy(navposes_reset_dict[frame_name])
                                last_reset_dict =  copy.deepcopy(navposes_reset_dict[frame_name])
                     
                            resets_on_crossing = navposes_settings_dict[frame_name]['connect_dict'][comp_name]['resets_on_crossing']
                            resets_crossing = navposes_settings_dict[frame_name]['connect_dict'][comp_name]['resets_crossing']
                                

                            navpose_reset_dict = nepi_nav.update_navpose_resets_dict_from_updates(navpose_reset_dict, navpose_update_dict, new_source_dict, last_source_dict, comp_name, resets_on_crossing, resets_crossing )
                            # if new_source_dict['pitch_deg'] != last_source_dict['pitch_deg']:
                            #     self.msg_if.pub_debug("*****************")
                            #     self.msg_if.pub_debug("Updated reset reset dict update: " + str(navpose_update_dict['pitch_deg']))
                            #     self.msg_if.pub_debug("Updated reset reset dict source: " + str(new_source_dict['pitch_deg']))
                            #     self.msg_if.pub_debug("Updated reset reset dict       : " + str(last_source_dict['pitch_deg']))
                            #     self.msg_if.pub_debug("Updated reset reset dict reset : " + str(last_reset_dict['pitch_deg']))
                            #     self.msg_if.pub_debug("Updated reset reset dict       : " + str(navpose_reset_dict['pitch_deg']))
                                    


                            self.navposes_reset_dict_lock.acquire()
                            self.navposes_reset_dict[frame_name] = navpose_reset_dict
                            self.navposes_reset_dict_lock.release()

                            last_time = self.navposes_reset_times_dict[frame_name][comp_name]['last_time']
                            cur_time = nepi_utils.get_time()
                            times = self.navposes_reset_times_dict[frame_name][comp_name]['times']
                            times.pop(0)  # Remove first element
                            times.append(cur_time - last_time)  # Add new time difference
                            self.navposes_reset_times_dict[frame_name][comp_name]['times'] = times  # Assign back to dict
                            self.navposes_reset_times_dict[frame_name][comp_name]['last_time'] = cur_time

                            self.navposes_reset_states_dict[frame_name][comp_name] = True
                            #self.msg_if.pub_debug("navpose_reset_dict: " + str(navpose_reset_dict))



    ### Setup a regular background navpose get and publish timer callback
    def _getPublishSaveDataCb(self,timer):
        start_time = nepi_utils.get_time()
        try:
            self._getPublishSaveDataWork()
        except Exception as e:
            self.msg_if.pub_debug("_getPublishSaveDataCb error: " + str(e))
        end_time = nepi_utils.get_time()
        rate = self.max_pub_rate
        delay = float(1) / rate - (end_time - start_time)
        if delay < 0.01:
            delay = 0.01
        nepi_sdk.start_timer_process(delay, self._getPublishSaveDataCb, oneshot = True)

    def _getPublishSaveDataWork(self):
        timestamp = nepi_utils.get_time()

        # Frames come and go from other threads, so every shared dict is copied
        # under its lock, and the pass works from those copies. _getPublishSaveDataCb
        # keeps the loop running through an exception, so a lock must never be
        # left held by one: hence with blocks, not acquire/release.
        with self.navposes_fixed_dict_lock:
            navposes_fixed_dict = copy.deepcopy(self.navposes_fixed_dict)

        with self.navposes_init_dict_lock:
            navposes_init_dict = copy.deepcopy(self.navposes_init_dict)

        with self.navposes_update_dict_lock:
            navposes_update_dict = copy.deepcopy(self.navposes_update_dict)

        with self.navposes_offset_dict_lock:
            navposes_offset_dict = copy.deepcopy(self.navposes_offset_dict)

        with self.navposes_reset_dict_lock:
            navposes_reset_dict = copy.deepcopy(self.navposes_reset_dict)


        navposes_solution_msg = NavPoses()
        navposes_solution_msg.navpose_frames = []
        navposes_solution_msg.navposes = []

        with self.navposes_settings_dict_lock:
            navposes_settings_dict = copy.deepcopy(self.navposes_settings_dict)

        for frame_name in navposes_settings_dict.keys():

            navpose_settings_dict = navposes_settings_dict[frame_name]

            # Publish NavPose if Needed
            cur_time = nepi_utils.get_time()
            last_time = cur_time
            if frame_name in self.navposes_pub_times_dict.keys():
                last_time = self.navposes_pub_times_dict[frame_name]['last_time']
            timer = cur_time - last_time
            rate = navpose_settings_dict['max_pub_rate']
            delay = float(1.0)/rate
            
            if self.node_if is not None and (timer > delay):                
                #self.msg_if.pub_debug("Using NavPose Rate:Delay:Timer : " + str([rate,delay,timer]), throttle_s = 2)

                ### Update Solution Navpose
                navpose_solution = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
                #self.msg_if.pub_debug("Navpose Solution Start: " + str(navpose_solution.keys()))

                ###############navpose_solution
                ## Apply Fixed and Init Updates

                ### Update Fixed Navpose
                navpose_fixed_dict = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
                if frame_name in navposes_fixed_dict.keys():
                    navpose_fixed_dict = navposes_fixed_dict[frame_name]

                ### Update Init Navpose
                navpose_init_dict = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
                if frame_name in navposes_init_dict.keys():
                    navpose_init_dict = navposes_init_dict[frame_name]

                if navpose_fixed_dict != nepi_nav.BLANK_NAVPOSE_DICT:
                    fixed_for_init = copy.deepcopy(navpose_fixed_dict)
                    for comp_name in self.BLANK_CONNECT_DICT.keys():
                        has_name = 'has_' + comp_name
                        comp_init_topic = navpose_settings_dict['connect_dict'][comp_name]['init_topic']
                        if comp_init_topic == 'Fixed':
                            fixed_for_init[has_name] = True
                        else:
                            fixed_for_init[has_name] = False

                    navpose_init_dict = nepi_nav.update_navpose_dict_from_dict(navpose_init_dict, fixed_for_init)
                
                if navpose_init_dict != nepi_nav.BLANK_NAVPOSE_DICT:
                    navpose_solution = nepi_nav.update_navpose_dict_from_dict(navpose_solution, navpose_init_dict)

                #self.msg_if.pub_debug("Navpose Solution Init: " + str(navpose_solution.keys()))

                ###############
                ## Apply Updates

                navpose_update_dict = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
                if frame_name in navposes_update_dict.keys():
                    navpose_update_dict = navposes_update_dict[frame_name]

                if navpose_update_dict != nepi_nav.BLANK_NAVPOSE_DICT:
                    navpose_update_dict = copy.deepcopy(navpose_update_dict)
                    # for comp_name in self.BLANK_CONNECT_DICT.keys():
                    #     has_name = 'has_' + comp_name
                    navpose_solution = nepi_nav.update_navpose_dict_from_dict(navpose_solution, navpose_update_dict)
                    #self.msg_if.pub_debug("Navpose Solution Source Offsets: " + str(navpose_solution.keys()))
                    
                ###############
                # Apply Offset Updates
                navpose_offset_dict = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
                if frame_name in navposes_offset_dict.keys():
                    navpose_offset_dict = navposes_offset_dict[frame_name]

                if navpose_offset_dict != nepi_nav.BLANK_NAVPOSE_DICT:
                    navpose_solution = nepi_nav.update_navpose_dict_from_offsets(navpose_solution, navpose_offset_dict)

                ###############
                ## Apply Reset Updates
                navpose_reset_dict = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
                if frame_name in navposes_reset_dict.keys():
                    navpose_reset_dict = navposes_reset_dict[frame_name]

                if navpose_reset_dict != nepi_nav.BLANK_NAVPOSE_DICT:
                    navpose_solution = nepi_nav.update_navpose_dict_from_offsets(navpose_solution, navpose_reset_dict)

                ###############
                ## Apply Pan Tilt Frame
                # The pan_tilt_* fields computed when a pan_tilt component message arrives
                # see only that component, so they are recomputed here from the merged
                # solution to combine the frame's heading, orientation and position with
                # the pan and tilt.
                if navpose_solution['has_pan_tilt'] == True:
                    pt_transform_dict = copy.deepcopy(nepi_nav.BLANK_TRANSFORM_DICT)
                    if navpose_settings_dict.get('apply_transforms', True) == True:
                        pt_connect = navpose_settings_dict['connect_dict'].get('pan_tilt', dict())
                        type_name = 'update' if navpose_update_dict.get('has_pan_tilt', False) == True else 'init'
                        transform_dict = copy.deepcopy(nepi_nav.BLANK_TRANSFORM_DICT)
                        transform_dict = pt_connect.get(type_name + '_transform', transform_dict)
                        # transform_dict['x_m'] = -1 * transform_dict['x_m'] 
                        # transform_dict['y_m'] = -1 * transform_dict['y_m']
                        # transform_dict['z_m'] = -1 * transform_dict['z_m']
                        transform_dict['roll_deg'] = -1 * transform_dict['roll_deg'] 
                        transform_dict['pitch_deg'] = -1 * transform_dict['pitch_deg']
                        transform_dict['yaw_deg'] = -1 * transform_dict['yaw_deg']
                        transform_dict['heading_deg'] = -1 * transform_dict['heading_deg']
                    #[y1,pty1] =[navpose_solution['yaw_deg'],navpose_solution['pan_tilt_yaw_deg']]
                    navpose_solution = nepi_nav.transform_pt_navpose_dict(navpose_solution, transform_dict, pt_transform_dict)
                    #[y2,pty2] =[navpose_solution['yaw_deg'],navpose_solution['pan_tilt_yaw_deg']]
                    #self.msg_if.pub_warn("Got transformed yaw and pt yaw", data = [y1,pty1,y2,pty2], throttle_s = 5)
                    #self.msg_if.pub_warn("Got transformed solution", data = navpose_solution, throttle_s = 5)
                #############################
                ### Update Navposes Solutions
                timestamp = nepi_utils.get_time()
                self.navposes_solution_dict_lock.acquire()
                self.navposes_solution_dict[frame_name] = navpose_solution
                self.navposes_solution_dict_lock.release()
                navpose_solution_msg = nepi_nav.convert_navpose_dict2msg(navpose_solution, timestamp, frame_name, frame_name)
                # self.msg_if.pub_warn("Got Navpose msg", data = navpose_solution_msg, throttle_s = 5)
                navposes_solution_msg.navpose_frames.append(frame_name)
                navposes_solution_msg.navposes.append(navpose_solution_msg)
    
                last_navposes_save_dict = copy.deepcopy(nepi_nav.BLANK_NAVPOSE_DICT)
                if frame_name in self.navposes_save_dict.keys():
                    last_navposes_save_dict = copy.deepcopy(self.navposes_save_dict[frame_name])
                # self.msg_if.pub_debug("Navpose Solution Save Dict: " + str(navpose_solution))
                # self.msg_if.pub_debug("Navpose Last Save Dict: " + str(last_navposes_save_dict))
                heartbeat_delay = float(1.0)/self.MIN_PUB_RATE
                last_time = self.navposes_pub_times_dict[frame_name]['last_time']
                timer = nepi_utils.get_time() - last_time

                if last_navposes_save_dict != navpose_solution or timer > heartbeat_delay:
                    self.navposes_pub_times_dict[frame_name]['last_time'] = nepi_utils.get_time()
                    self.navposes_pubs_dict_lock.acquire()

                    if frame_name in self.navposes_pubs_dict.keys():
                        #self.msg_if.pub_warn("Publishing Navpose Solution Msg", data = navpose_solution_msg, throttle_s = 5)
                        try:
                            if self.navpose_pubs_published == False:
                                #self.msg_if.pub_warn("Publishing Navpose Solution Msg: " + str(navpose_solution_msg), throttle_s = 5)
                                self.navpose_pubs_published = True

                            self.navposes_pubs_dict[frame_name].publish_pub('navpose',navpose_solution_msg)
                            self.navposes_pub_msg_dict[frame_name] = copy.deepcopy(navpose_solution_msg)
                            self.navposes_pub_fixed_msg_dict[frame_name] = copy.deepcopy(nepi_nav.convert_navpose_dict2msg(navpose_fixed_dict, 
                                                                                                        timestamp,  frame_name, frame_name))
 
                                

                        except Exception as e:
                            self.msg_if.pub_warn("Navpose Publishing Failed: " + str(e))

                    self.navposes_pubs_dict_lock.release()

                    last_time = self.navposes_pub_times_dict[frame_name]['last_time']
                    cur_time = nepi_utils.get_time()
                    times = self.navposes_pub_times_dict[frame_name]['times']
                    times.pop(0)  # Remove first element
                    times.append(cur_time - last_time)  # Add new time difference
                    self.navposes_pub_times_dict[frame_name]['times'] = times  # Assign back to dict
                    self.navposes_pub_times_dict[frame_name]['last_time'] = cur_time  # Assign back to dict


                if last_navposes_save_dict != navpose_solution:
                    save_enabled = self.save_data_if.data_product_save_enabled(frame_name) == True
                    should_save = self.save_data_if.data_product_should_save(frame_name) == True
                    snapshot_enabled = self.save_data_if.data_product_snapshot_enabled(frame_name) == True
                    save_navpose = should_save or snapshot_enabled
                    time_ns = nepi_utils.get_time()
                    key_name = int(math.floor(time_ns * 1000))
                    filename = None
                    if frame_name in self.navposes_filenames_dict.keys():
                        filename = self.navposes_filenames_dict[frame_name]
                    if self.save_data_if is not None and save_navpose == True:
                        # if snapshot_enabled == True:
                        #     self.msg_if.pub_debug("Navpose Solution Save Dict: " + str(navpose_solution))
                        filename = self.save_data_if.save(frame_name,navpose_solution, timestamp = time_ns, filename = filename, key_name = key_name)
                        if save_enabled == False:
                            filename = None
                        self.navposes_filenames_dict[frame_name] = filename
                        self.navposes_save_dict[frame_name] = copy.deepcopy(navpose_solution)


    def _publishStatusCb(self,timer):
        self.publish_status()


    def publish_status(self):
        """Publish the manager status, the navposes status and each frame's status.

        Called from the 1 s status timer and from any thread that changes a
        setting. A failed pass is logged and the next one runs normally. An
        exception escaping the status timer would end it for good, silencing
        every frame status, and every consumer of a frame would then report it
        not connected.
        """
        with self.status_lock:
            try:
                self._publishStatusWork()
            except Exception as e:
                self.msg_if.pub_warn("Failed to publish navpose status: " + str(e), throttle_s = 10)


    def _publishStatusWork(self):

        self.status_msg.frame_nav_options = self.NAVPOSE_NAV_FRAME_OPTIONS
        self.status_msg.frame_nav = self.frame_nav
        self.status_msg.frame_alt_options = self.NAVPOSE_ALT_FRAME_OPTIONS
        self.status_msg.frame_alt = self.frame_alt
        self.status_msg.frame_depth_options = self.NAVPOSE_DEPTH_FRAME_OPTIONS
        self.status_msg.frame_depth = self.frame_depth
        self.status_msg.sync_transforms = self.sync_transforms
        if self.node_if is not None:
            if self.status_published == False:
                # self.msg_if.pub_debug("Publishing first status msg: " + str(self.status_msg))
                # self.msg_if.pub_debug("Publishing NavPoses status msg: " + str(self.navposes_status_msg))
                pass
            #self.msg_if.pub_debug("Publishing status message: " + str(self.status_msg))
            self.node_if.publish_pub('status_pub',self.status_msg)
            self.status_published = True
            self.node_if.publish_pub('navposes_status_pub',self.navposes_status_msg)


            navpose_status_msg = NavPoseStatus()
            navpose_status_msg.node_name = self.node_name
            navpose_status_msg.save_data_topic = self.status_msg.save_data_topic
            navpose_status_msg.data_source_description = 'NavPose Mgr'
            navpose_status_msg.frame_nav = self.frame_nav
            navpose_status_msg.frame_altitude = self.frame_alt
            navpose_status_msg.frame_depth = self.frame_depth
           
            with self.navposes_settings_dict_lock:
                navposes_settings_dict = copy.deepcopy(self.navposes_settings_dict)
            for frame_name in navposes_settings_dict.keys():
                if frame_name in self.navposes_pub_fixed_msg_dict.keys() and frame_name in self.navposes_pubs_dict.keys():
                    try:
                        navpose_fixed_msg = self.navposes_pub_fixed_msg_dict[frame_name]
                        self.navposes_pubs_dict[frame_name].publish_pub('navpose_fixed',navpose_fixed_msg)
                    except:
                        pass
                # self.navposes_pubs_dict[frame_name].publish_pub('navpose_init',nepi_nav.convert_navpose_dict2msg(navpose_init_dict, timestamp,  frame_name, frame_name))
                # self.navposes_pubs_dict[frame_name].publish_pub('navpose_update',nepi_nav.convert_navpose_dict2msg(navpose_update_dict, timestamp,  frame_name, frame_name))
                # self.navposes_pubs_dict[frame_name].publish_pub('navpose_offset',nepi_nav.convert_navpose_dict2msg(navpose_offset_dict, timestamp,  frame_name, frame_name))
                # self.navposes_pubs_dict[frame_name].publish_pub('navpose_reset',nepi_nav.convert_navpose_dict2msg(navpose_reset_dict, timestamp,  frame_name, frame_name))
          
               
                                

                if frame_name in self.navposes_pubs_dict.keys():
                    navpose_status_msg.frame_name = frame_name
                    navpose_status_msg.data_ref_description = frame_name
                    navpose_status_msg.navpose_topic = self.base_namespace + '/navposes/' + frame_name + '/navpose'



                    try:


                        times = self.navposes_pub_times_dict[frame_name]['times']
                        last_time = self.navposes_pub_times_dict[frame_name]['last_time']           
                        navpose_status_msg.avg_pub_rate = sum(times) / len(times)
                        navpose_status_msg.last_pub_sec = last_time
                        navpose_status_msg.stats_message = ""

                        if frame_name in self.navposes_pub_fixed_msg_dict.keys():
                            navposes_pub_fixed_msg_dict = self.navposes_pub_fixed_msg_dict[frame_name]
                            navpose_status_msg.navpose_msg = navpose_msg


                        # self.msg_if.pub_warn("Navpose Status msg: ", data = NavPoseStatus(), color = 'BLUE', throttle_s = 10)
                        # self.msg_if.pub_warn("Navpose Status Publishing: ", data = navpose_status_msg, throttle_s = 10)
                    
                        self.navposes_pubs_dict[frame_name].publish_pub('navpose_status',navpose_status_msg)

                    except Exception as e:
                        self.msg_if.pub_warn("Navpose Publishing Failed: " + str(e))
                        pass
        



    def _cleanupActions(self):
        self.msg_if.pub_info("Shutting down: Executing script cleanup actions")


#########################################
# Main
#########################################


if __name__ == '__main__':
    NavPoseMgr()



