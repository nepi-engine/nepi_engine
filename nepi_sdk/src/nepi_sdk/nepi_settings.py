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
import copy

from nepi_sdk import nepi_sdk
from nepi_sdk import nepi_utils
from nepi_sdk import nepi_controls

from std_msgs.msg import Empty, Int8, UInt32, Int32, Bool, String, Float32, Float64

from nepi_interfaces.msg import Control, SettingsStatus




logger = nepi_sdk.sdk_logger


#########################
### Controls Helper Functions




def get_publisher_namespaces(topics_list = None, types_list = None):
    topics_list = nepi_sdk.find_topics_by_msg('SettingsStatus', topics_list = topics_list, types_list = types_list)
    namespaces_list = []
    for topic in topics_list:
        namespaces_list.append(os.path.dirname(topic.replace('/status','')))
    return namespaces_list


############################################################
# Status Msg Functions

def create_status_msg( name = '', display_name = '', description = ''):
  status_msg = SettingsStatus()
  name = nepi_utils.get_clean_name(str(name))
  status_msg.name= name
  if display_name == '':
    display_name = name
  status_msg.display_name= str(display_name)
  if description == '':
    description = name
  status_msg.description= str(description)
  return status_msg


def update_status_msg( status_msg, settings_dict):
  if status_msg is None:
    status_msg = SettingsStatus()


  names_list = [] 
  types_list = [] 
  msgs_list = [] 

  try:
    names = list(settings_dict.keys())
  except Exception as e:
    logger.log_warn("Update Setting Status Failed: could not read control names from controls dict: " + str(e))
    names = []
  for name in names:
    setting_dict = settings_dict[name]
    if isinstance(setting_dict,dict):
      try:
        
        setting_type = setting_dict['type']
        if setting_type == 'Discrete':
          setting_type = 'Selection'
        setting_dict['type'] = setting_type
        if setting_type in nepi_controls.CONTROL_TYPES:

          # Convert value to a string list for the Control msg. The settings dict
          # already holds every value as a one-entry-per-value list.
          # This function reports; it does not edit.
          msg_value = nepi_controls.get_value_list(setting_dict['value'])

          if setting_type in nepi_controls.TRIGGER_TYPES:
            # Held as the time it was last fired, reported as seconds since, -999
            # for never. 'Trigger' is the retired spelling of this type.
            fired_at = 0
            try:
              fired_at = float(msg_value[0])
            except Exception as e:
              fired_at = 0
            if fired_at <= 0:
              msg_value = [str(-999)]
            else:
              msg_value = [str(nepi_utils.get_time() - fired_at)]

          msg_dict = nepi_sdk.convert_msg2dict(Control())
          for key in msg_dict.keys():
            if key in setting_dict.keys():
              msg_dict[key] = setting_dict[key]
          msg_dict['value'] = msg_value

          setting_msg = Control()


          try:
            setting_msg.name = setting_dict['name']
            setting_msg.description = setting_dict['description']
            setting_msg.type = setting_dict['type']
            setting_msg.param = setting_dict['param']
            setting_msg.options = setting_dict['options']
            setting_msg.round = setting_dict['round']

            setting_msg.min_bound = float(setting_dict['min_bound'])
            setting_msg.max_bound = float(setting_dict['max_bound'])
            setting_msg.delta_bound = float(setting_dict['delta_bound'])
            setting_msg.dir_bound = float(setting_dict['dir_bound'])

            setting_msg.value = setting_dict['value']


            setting_msg.display_disabled = setting_dict['display_disabled']
            setting_msg.display_hidden = setting_dict['display_hidden']
            setting_msg.display_name = setting_dict['display_name']
            setting_msg.display_options = setting_dict['display_options']
            setting_msg.value_names = setting_dict['value_names']
            setting_msg.display_round = setting_dict['display_round']
            setting_msg.display_row = nepi_controls.cleanDisplayRow(setting_dict.get('display_row',False))
            setting_msg.display_bounds = setting_dict['display_bounds']
            setting_msg.display_group = setting_dict['display_group']
            setting_msg.display_width = setting_dict['display_width']
          except Exception as e:
            logger.log_warn("Failed to convert dict to msg: " + str(e), throttle_s = 5, throttle_n = True)


          #logger.log_debug("got Settings Control msg from dict:  " + str([setting_msg,msg_dict,setting_dict]), throttle_s = 10)
          if setting_msg is not None:
            names_list.append(name)
            types_list.append(setting_type)
            msgs_list.append(setting_msg)
        else:
          # Same fall-through as create_controls_dict: a control that made
          # it into the dict but carries a type this list does not know is simply
          # left out of the status message, so the RUI never sees it.
          logger.log_warn("Update Settings Status Failed: invalid type", data =setting_dict, throttle_s = 5)
      except Exception as e:
        # A failure here drops the control from the published status. Throttled,
        # unlike create_controls_dict: this runs on every status publish, not once
        # at registration.
        logger.log_warn("Update Settings Status Failed", data = [e,setting_dict], throttle_s = 5)
    status_msg.controls_name_list = names_list
    status_msg.controls_msg_list = msgs_list
  return status_msg
