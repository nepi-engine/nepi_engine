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
import sys
import zipfile
import getpass
import importlib
import subprocess
import shutil
import signal


import numpy as np
import time
import usb
import copy
from serial.tools import list_ports

from nepi_sdk import nepi_sdk
from nepi_sdk import nepi_utils

logger = nepi_sdk.sdk_logger

#######################
### Driver Utility Functions

DRIVERS_FOLDER = '/opt/nepi/nepi_engine/lib/nepi_drivers'
DRIVER_FILE_TYPES = ['Node','Driver', 'Discovery']
DRIVER_KEYS = ['node','driver','discovery']


def getDriversDict(search_path):
    drvs_dict = dict()
    # Find driver files
    ind = 0
    if os.path.exists(search_path):
        if search_path[-1] == "/":
            search_path = search_path[:-1]
        sys.path.append(search_path)
        #logger.log_info("Searching for drivers in path: " + search_path)
        for f in os.listdir(search_path):
          if f.endswith(".yaml") and f.find("params") != -1: 
                  try:
                    file_path = os.path.join(search_path,f)
                    read_dict = nepi_utils.read_yaml_2_dict(file_path)
                  except Exception as e:
                    logger.log_debug("Failed to import param file: " + f + " " + str(e))
                    continue
                  if 'driver' in read_dict.keys():
                    new_dict = read_dict['driver']
                    try:
                      pkg_name = new_dict['pkg_name']
                      #logger.log_debug("Got drvs dict: " + str(new_dict))
                      new_dict['param_file_name'] = os.path.basename(f)
                      new_dict['path'] = DRIVERS_FOLDER
                      new_dict['order'] = -1
                      new_dict['active'] = False
                      new_dict['msg'] = ""
                      if 'group_id' not in new_dict.keys():
                        new_dict['group_id'] = 'None'
                      if 'display_name' not in new_dict.keys():
                        new_dict['display_name'] = pkg_name      
                      if 'DRIVER_DICT' not in new_dict.keys():
                        new_dict['DRIVER_DICT'] = dict()
                        new_dict['DRIVER_DICT']['file_name'] != 'None'
                      if 'DISCOVERY_DICT' not in new_dict.keys():
                        new_dict['DISCOVERY_DICT'] = dict()
                        new_dict['DISCOVERY_DICT']['file_name'] != 'None'
                        new_dict['DISCOVERY_DICT']['node_name'] = 'None'
                      else:
                        node_name = new_dict['DISCOVERY_DICT']['file_name'].split('.')[0]
                        new_dict['DISCOVERY_DICT']['node_name'] = node_name
                      if 'OPTIONS' not in new_dict['DISCOVERY_DICT'].keys():
                        new_dict['DISCOVERY_DICT']['OPTIONS'] = 'None'
                      if new_dict['DISCOVERY_DICT']['OPTIONS'] == 'None':
                        new_dict['DISCOVERY_DICT']['OPTIONS'] = dict()
                        new_dict['DISCOVERY_DICT']['OPTIONS']['None'] = dict()
                        new_dict['DISCOVERY_DICT']['OPTIONS']['None']['type'] = 'None'
                        new_dict['DISCOVERY_DICT']['OPTIONS']['None']['options'] = []
                        new_dict['DISCOVERY_DICT']['OPTIONS']['None']['default'] = 'None'

                      options_dict = new_dict['DISCOVERY_DICT']['OPTIONS']
                      # Clean up options
                      for option_name in options_dict.keys():
                        option_dict = new_dict['DISCOVERY_DICT']['OPTIONS'][option_name]
                        if 'options' not in option_dict.keys():
                          new_dict['DISCOVERY_DICT']['OPTIONS'][option_name]['options'] = []
                        default_val = options_dict[option_name]['default']
                        new_dict['DISCOVERY_DICT']['OPTIONS'][option_name]['value'] = default_val

                      # Make sure they are strings. A Selections option (a
                      # multi-select) holds a LIST of strings instead: str() of
                      # its list would store the list's repr, "['a', 'b']", which is
                      # none of its options.
                      for option_name in options_dict.keys():
                        if new_dict['DISCOVERY_DICT']['OPTIONS'][option_name].get('type') == 'Selections':
                          new_dict['DISCOVERY_DICT']['OPTIONS'][option_name]['default'] = getSelectionsList(new_dict['DISCOVERY_DICT']['OPTIONS'][option_name]['default'])
                          new_dict['DISCOVERY_DICT']['OPTIONS'][option_name]['value'] = getSelectionsList(new_dict['DISCOVERY_DICT']['OPTIONS'][option_name]['value'])
                        else:
                          new_dict['DISCOVERY_DICT']['OPTIONS'][option_name]['default'] = str(new_dict['DISCOVERY_DICT']['OPTIONS'][option_name]['default'])
                          new_dict['DISCOVERY_DICT']['OPTIONS'][option_name]['value'] = str(new_dict['DISCOVERY_DICT']['OPTIONS'][option_name]['value'])
                        for i, option in enumerate(new_dict['DISCOVERY_DICT']['OPTIONS'][option_name]['options']):
                          new_dict['DISCOVERY_DICT']['OPTIONS'][option_name]['options'][i] = str(new_dict['DISCOVERY_DICT']['OPTIONS'][option_name]['options'][i])

                      #logger.log_debug("Got driver dict from file: " + str(new_dict))

                      drvs_dict[pkg_name] = new_dict
                    except Exception as e:
                      logger.log_debug("Failed to get driver params from file: " + f + " " + str(e))
                  else:
                    logger.log_debug("Driver dict key not found in file: " + f )
    else:
        logger.log_debug("Driver path does not exist: " +  search_path)
    # Now assign factory orders
    drvs_dict = setFactoryDriverOrder(drvs_dict)
    return drvs_dict

def getSelectionsList(value):
  # The value of a Selections (multi-select) driver option as a list of
  # strings. Also accepts a comma-separated string, which is how a value saved
  # while the option was a single Selection reads back ('a,b'), and the str()
  # of a list ("['a', 'b']"), which older saved values hold, so a
  # saved value keeps its meaning instead of cleaning to nothing selected.
  if value is None:
    return []
  if isinstance(value, (list, tuple)):
    items = [str(item) for item in value]
  else:
    items = str(value).strip().strip('[]').split(',')
  values = []
  for item in items:
    item = item.strip().strip('\'"').strip()
    if item != '' and item not in values:
      values.append(item)
  return values

def printDict(drvs_dict):
  logger.log_debug('')
  logger.log_debug('*******************')
  logger.log_debug('Printing Drv Driver Dictionary')
  for driver_name in drvs_dict.keys():
    drv_dict = drvs_dict[driver_name]
    logger.log_debug('')
    logger.log_debug(driver_name)
    logger.log_debug(str(drv_dict))


def refreshDriversDict(drivers_path,drvs_dict):
  success = True
  if drivers_path[-1] == "/":
      drivers_path = drivers_path[:-1]
  get_drvs_dict = getDriversDict(drivers_path)
  #logger.log_debug('Updating Drvs Dict: ' + str(drvs_dict))
  #logger.log_debug('From Get Dict: ' + str(get_drvs_dict))
  for driver_name in get_drvs_dict.keys():
    if driver_name not in drvs_dict.keys():
      #logger.log_debug("Refresh setting drv : " + str(driver_name) + " to active state: " + str(False))
      get_drvs_dict[driver_name]['active'] = False
    else:
      #.log_debug('')
      #logger.log_debug('Updating drv: ' + driver_name)
      #logger.log_debug('Updating drv: ' + str(drvs_dict[driver_name]))
      active = False
      if 'active' in drvs_dict[driver_name].keys():
        active = drvs_dict[driver_name]['active']
      #logger.log_debug("Refresh updating drv : " + str(driver_name) + " to active state: " + str(active))
      get_drvs_dict[driver_name]['active'] = active
      order = -1
      if 'order' in drvs_dict[driver_name].keys():
        order = drvs_dict[driver_name]['order']
      get_drvs_dict[driver_name]['order'] = order
      drv_dict = drvs_dict[driver_name]
      if 'DISCOVERY_DICT' in drv_dict.keys():
        if 'OPTIONS' in drv_dict['DISCOVERY_DICT'].keys():
          options_dict = drvs_dict[driver_name]['DISCOVERY_DICT']['OPTIONS']
          get_options_dict = get_drvs_dict[driver_name]['DISCOVERY_DICT']['OPTIONS']
          for get_option_name in get_options_dict.keys():
            if get_option_name in options_dict.keys():
              cur_value = options_dict[get_option_name].get('value',None)
              #logger.log_debug('Using current drv option value: ' + str(driver_name) +":"+ str(get_option_name) +":"+ str(cur_value))
              if cur_value is not None:
                get_drvs_dict[driver_name]['DISCOVERY_DICT']['OPTIONS'][get_option_name]['value'] = cur_value
          #logger.log_debug('Refreshed options ' + str(driver_name) +" : "+ str( get_drvs_dict[driver_name]['DISCOVERY_DICT']['OPTIONS'][get_option_name] ))


  #logger.log_debug('Updated to: ' + str(get_drvs_dict))
  return get_drvs_dict

def getDriversByType(type,drvs_dict):
  type_dict = dict()
  for driver_name in drvs_dict.keys():
    drv_dict = drvs_dict[driver_name]
    driver_type = drv_dict['type']
    if driver_type == type:
      type_dict[driver_name] = drv_dict
  return type_dict


def setFactoryDriverOrder(drvs_dict):
  indexes = []
  factory_indexes = []
  man_ind = 0
  call_ind = 1000
  run_ind = call_ind * 1000
  launch_ind = run_ind * 1000
  catch_ind = launch_ind * 1000
  order = catch_ind
  for driver_name in drvs_dict.keys():
    drv_dict = drvs_dict[driver_name]
    if 'DISCOVERY_DICT' in drv_dict.keys():
      if drvs_dict[driver_name]['DISCOVERY_DICT']["file_name"] != "None":
        discovery_proc = drv_dict['DISCOVERY_DICT']['process']
        if discovery_proc == 'CALL':
          order = call_ind
        elif discovery_proc == 'RUN':
          order = run_ind 
        elif discovery_proc == 'LAUNCH':
          order = launch_ind
    while order in indexes:
      order += 1
    indexes.append(order)
  for val in indexes:
      factory_indexes.append(0)
  sorted_indexes = list(np.sort(indexes))
  for i in range(len(indexes)):
     factory_indexes[i] = sorted_indexes.index(indexes[i])
  for i, driver_name in enumerate(drvs_dict.keys()):
    drvs_dict[driver_name]['order'] = factory_indexes[i]
  return drvs_dict


def moveDriverTop(driver_name,drvs_dict):
  if driver_name in drvs_dict.keys():
    current_ordered_list = getDriversOrderedList(drvs_dict)
    current_order = current_ordered_list.index(driver_name)
    if current_order > 0:
      new_order = 0
      drvs_dict = setDriverOrder(driver_name,new_order,drvs_dict)
  return drvs_dict

def moveDriverBottom(driver_name,drvs_dict):
  if driver_name in drvs_dict.keys():
    current_ordered_list = getDriversOrderedList(drvs_dict)
    current_order = current_ordered_list.index(driver_name)
    if current_order < (len(current_ordered_list)-1):
      new_order = len(current_ordered_list) - 1
      drvs_dict = setDriverOrder(driver_name,new_order,drvs_dict)
  return drvs_dict

def moveDriverUp(driver_name,drvs_dict):
  if driver_name in drvs_dict.keys():
    current_ordered_list = getDriversOrderedList(drvs_dict)
    current_order = current_ordered_list.index(driver_name)
    if current_order > 0:
      new_order = current_order -1
      drvs_dict = setDriverOrder(driver_name,new_order,drvs_dict)
  return drvs_dict

def moveDriverDown(driver_name,drvs_dict):
  if driver_name in drvs_dict.keys():
    current_ordered_list = getDriversOrderedList(drvs_dict)
    current_order = current_ordered_list.index(driver_name)
    if current_order < (len(current_ordered_list)-1):
      new_order = current_order + 1
      drvs_dict = setDriverOrder(driver_name,new_order,drvs_dict)
  return drvs_dict

def setDriverOrder(driver_name,new_order,drvs_dict):
  if driver_name in drvs_dict.keys():
    ordered_list = getDriversOrderedList(drvs_dict)
    current_order = ordered_list.index(driver_name)
    driver_entry = ordered_list.pop(current_order)
    ordered_list.insert(new_order,driver_entry)
    for driver_name in drvs_dict.keys():
      drvs_dict[driver_name]['order'] = ordered_list.index(driver_name)
  return drvs_dict

def setDriverMsg(driver_name,msg,drvs_dict):
  if driver_name in drvs_dict.keys():
    drvs_dict[driver_name]['msg'] = str(msg)
  return drvs_dict

    

def getDriversOrderedList(drvs_dict):
  name_list = []
  order_list = []
  ordered_name_list = []
  for driver_name in drvs_dict.keys():
    name_list.append(driver_name)
    drv_dict = drvs_dict[driver_name]
    order = -1
    if 'order' in drv_dict.keys():
      order = drv_dict['order']
    if order == -1:
      order = 1000
    while(order in order_list):
      order += 0.1
    order_list.append(order)
  s = list(sorted(order_list))
  indexes = [s.index(x) for x in order_list]
  for val in order_list:
    ordered_name_list.append(0)
  for i,index in enumerate(indexes):
    ordered_name_list[index] = name_list[i]
  return ordered_name_list

def getDriversByActive(drvs_dict):
  active_dict = dict()
  for drv_name in drvs_dict.keys():
    drv_dict = drvs_dict[drv_name]
    driver_active = drv_dict['active']
    if driver_active == True:
      active_dict[drv_name] = drv_dict
  return active_dict

def getDriverFilesList(drivers_path):
  drivers_list = []
  file_list = []
  if drivers_path != '':
    if os.path.exists(drivers_path):
      [file_list, num_files] = nepi_utils.get_file_list(drivers_path,"py")
  for f in file_list:
    drivers_list.append(f.split(".")[0])
  return drivers_list
  
def getDriverPackagesList(install_path):
  pkg_list = []
  file_list = []
  if install_path != '':
    if os.path.exists(install_path):
      [file_list, num_files] = nepi_utils.get_file_list(install_path,"zip")
  for pkg in file_list:
    pkg_list.append(os.path.basename(pkg))
  return pkg_list



def installDriverPkg(pkg_name,drvs_dict,install_from_path,drivers_path):
    success = True
    if install_from_path[-1] == "/":
      install_from_path = install_from_path[:-1]
    if drivers_path[-1] == "/":
      search_path = drivers_path[:-1]

    if os.path.exists(install_from_path) == False:
      logger.log_debug("Install package source folder does not exist: " + install_from_path)
      return False, drvs_dict
    if os.path.exists(drivers_path) == False:
      logger.log_debug("Install drivers destination folder does not exist: " + drivers_path)
      return False, drvs_dict
    pkg_list = getDriverPackagesList(install_from_path)
    if pkg_name not in pkg_list:
      logger.log_debug("Install package for not found in install folder: " + pkg_name + " " + install_from_path)
      return False, drvs_dict
    os_user = getpass.getuser()
    os.system('chown -R ' + 'nepi:nepi' + ' ' + install_from_path)
    os.system('chown -R ' + 'nepi:nepi' + ' ' + drivers_path)
    os.system('chown -R ' + 'nepi:nepi' + ' ' + params_path)
    pkg_path = install_from_path + "/" + pkg_name
    driver_path = drivers_path
    try:
      pkg = zipfile.ZipFile(pkg_path)
      pkg_files = pkg.namelist()

    except Exception as e:
      logger.log_debug("" + str(e))
      success = False
    if success:
      # Create a list of files
      driver_files = []
      for pkg_file in pkg_files:
        if pkg_file.endswith(".yaml"):
          driver_file = driver_path + "/" + pkg_file
        driver_files.append(driver_file)
      for file in driver_files:
        if os.path.exists(file):
          try:
            os.remove(file)
          except Exception as e:
            success = False
            logger.log_debug(str(e))
      if success:
        # Unzip the package to the Driver path
        with zipfile.ZipFile(pkg_path,"r") as zip_ref:
          zip_ref.extractall(driver_path)
        # Check for success
        for f in driver_files:
          if os.path.exists(f) == False:
            success = False
          else:
            os.system('chown -R ' + 'nepi:nepi' + ' ' + f)
            new_f = os.path.join(drivers_path,os.path.basename(f))
            try:
              os.rename(f,new_f)
              os.system('chown -R ' + 'nepi:nepi' + ' ' + new_f)
            except Exception as e:
              ospy.logwarn("NEPI_DRV: Failed to move param file to new location: " + new_f + " " + str(e))
              success = False
    drvs_dict = updateDriversDict(driver_path,drvs_dict)
    return success, drvs_dict 



def removeDriver(driver_name,drvs_dict,drivers_path,backup_path = None):
    success = True   
    if driver_name not in drvs_dict.keys():
      logger.log_debug("Driver for removal request does not exist: " + driver_name)
      return False, drvs_dict
    drv_dict = drvs_dict[driver_name]

    param_file = os.path.join(drivers_path,drv_dict['param_file_name'])
    node_file = os.path.join(drivers_path,drv_dict['NODE_DICT']['file_name'])
    discovery_file = os.path.join(drivers_path,drv_dict['DISCOVERY_DICT']['file_name'])
    driver_file = os.path.join(drivers_path,drv_dict['DRIVER_DICT']['file_name'])

    file_list = []
    file_list.append(param_file)
    file_list.append(node_file)
    file_list.append(discovery_file)
    file_list.append(driver_file)

    os_user = getpass.getuser()
    for i,file in enumerate(file_list):
      if file == 'None' or os.path.exists(file) == False:
        file_list.remove(file)
      else:
        os.system('chown -R ' + 'nepi:nepi' + ' ' + filepath)
    # Create an backup package from driver files
    logger.log_info("Removing driver files: " + str(file_list))      
    if backup_path != None:
      if backup_path[-1] == "/":
        backup_path = backup_path[:-1]
      if os.path.exists(backup_path) == False:
        backup_path = None
      else:
        os.system('chown -R ' + 'nepi:nepi' + ' ' + backup_path)
        zip_file = backup_path + "/" + driver_name + ".zip"
        logger.log_info("Backing up removed file to: " + zip_file)
        try:
          zip = zipfile.ZipFile(zip_file, "w", zipfile.ZIP_DEFLATED)
          for file in file_list:
            zip.write(file, os.path.basename(file), compress_type=zipfile.ZIP_DEFLATED)
          zip.close()
          zip = None
        except Exception as e:
          logger.log_debug("Failed to backup driver: " + str(e))
          if os.path.exists(zip_file) == True:
            try:
              zip.close()
            except Exception as e:
              logger.log_debug(str(e))
        for file in file_list:
          if os.path.exists(file) == True:
            try:
              os.remove(file)
            except Exception as e:
              success = False
              logger.log_debug("Failed to remove driver file: " + file + " " + str(e))

    if success:
      del drvs_dict[driver_name]
    return success, drvs_dict



def launchDriverNode(file_name, driver_node_name, device_path = None):
  sub_process = None
  msg = 'Success'
  success = False
  if device_path is None:
    device_node_run_cmd = ['rosrun', 'nepi_drivers', file_name, '__name:=' + driver_node_name]
  else:
    device_node_run_cmd = ['rosrun', 'nepi_drivers', file_name, '__name:=' + driver_node_name, '_device_path:=' + device_path]
  try:
    sub_process = subprocess.Popen(device_node_run_cmd)
    success = True
  except Exception as e:
    msg = str("Failed to launch node with exception: " + driver_node_name + " " + str(e))
    logger.log_debug(msg)
  if success: 
    if sub_process.poll() is not None:
      msg = ("Failed to start " + driver_node_name + " via " + " ".join(x for x in device_node_run_cmd) + " (rc =" + str(sub_process.returncode) + ")")
      logger.log_error(msg)
      sub_process = None
      success = False
  return success, msg, sub_process


def killDriverNode(node_namespace,sub_process):
    # SIGINT first: roscpp nodes (mavros) handle only SIGINT, so SIGTERM killed
    # them before they could unregister, and the dead node stayed in the master
    # for every topic lookup (nav_sim kept binding its GPS to a dead mavros).
    # rospy maps SIGINT and SIGTERM to the same shutdown handler, so a Python
    # node shuts down exactly as before. SIGTERM, then SIGKILL, still follow
    # for a process that ignores SIGINT.
    success = False
    for stop_signal, wait_sec in [(signal.SIGINT, 3), (signal.SIGTERM, 2), (signal.SIGKILL, 1)]:
      if sub_process.poll() is not None:
        break
      try:
        sub_process.send_signal(stop_signal)
      except Exception:
        pass
      wait_time = 0
      while wait_time < wait_sec and sub_process.poll() is None:
        time.sleep(0.2)
        wait_time += 0.2
    if sub_process.poll() is not None:
      success = True
    return success
        

def importDriverClass(file_name,file_path,module_name,class_name):
      module_class = None
      success = False
      msg = "failed"
      file_list = os.listdir(file_path)
      #logger.log_debug("Looking for driver file: " + str(file_name) + " : " + str(file_list))
      if file_name in file_list:
        sys.path.append(file_path)
        try:
          module = importlib.import_module(module_name)
          try:
            module_class = getattr(module, class_name)
            success = True
            msg = 'success'
          except Exception as e:
            logger.log_debug("Failed to import class from module with exception: " + class_name +" "+ module_name +" "+ str(e))
        except Exception as e:
            logger.log_debug("Failed to import module with exception: " + module_name +" "+ str(e))
      else:
        logger.log_debug("Failed to find file in path: " + file_name +" "+ file_path)
      return success, msg, module_class


def unimportDriverClass(module_name):
    success = True
    if module_name in sys.modules:
        try:
           sys.modules.pop(module_name)
        except:
            logger.log_info("Failed to clordered_unimport module: " + module_name)
        if module_name in sys.modules:
          success = False
    return success


#######################
### Serial Port Utility Functions

STANDARD_BUAD_RATES = [110, 150, 300, 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600]

SERIAL_PORT_DICT_ENTRY = dict(    vendor_id = 0,
                        product_id = 0,
                        manf_str = "None",
                        buad_rates = []
                   )
                  

def getSerialPortDict():
  port_dict = dict()

  devs = usb.core.find(find_all=True)
  port = list_ports.comports()
  product_id = 0
  for port in sorted(port):
    entry = copy.deepcopy(SERIAL_PORT_DICT_ENTRY)
    entry["vender_id"] = port.vid
    for dev in devs:
      if dev.idVendor == port.vid:
        product_id = dev.idProduct
        break
    entry["product_id"] = product_id
    entry["manf_str"] = port.manufacturer
    port_dict[port.device] = entry
  return port_dict

### Function for checking if port is available
def checkSerialPorts(port_str):
    success = False
    port = list_ports.comports()
    for loc, desc, hwid in sorted(port):
      if loc == port_str:
        success = True
    return success





  
