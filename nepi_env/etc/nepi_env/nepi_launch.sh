#! /bin/bash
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

cur_dir=$(pwd)

ETC_FOLDER=/opt/nepi/etc
NEPI_ETC_SCRIPTS=${ETC_FOLDER}/scripts

BASHRC=/home/nepi/.bashrc
echo "Sourcing NEPI Bashrc: ${BASHRC}"
source $BASHRC

NEPI_UTILS=/home/nepi/.nepi_bash_utils
echo "Sourcing NEPI Utils: ${NEPI_UTILS}"
source $NEPI_UTILS

sudo sudo mkdir ${SCFG}/patch 2>/dev/null
patch_folder=${SCFG}/patch
if [ -n "$(find "$patch_folder" -maxdepth 0 -type d -empty 2>/dev/null)" ]; then
  echo "No NEPI patches found"
else
  echo "RSYNCing NEPI Patch"
  cat "${patch_folder}/nepi_patch.txt" 2>/dev/null
  sudo rsync -avhr ${SCFG}/patch/ /opt
fi







# nepi_count=$(process_count "nepi_engine")
# if [[ "$nepi_count" -gt 1 ]]; then
# 	echo ""
# 	echo "NEPI Engine Still Running!"
# 	echo ""
# 	echo "Run 'nepistop' and try again."
# else


	#####################################

	echo "Running NEPI Setup Scripts"
	source /opt/nepi/nepi_engine/setup.sh
	if [[ "$?" -ne 0 ]]; then
		echo "ERROR! Failed to call nepi_engine setup script from /opt/nepi/nepi_engine/setup.sh"
		return 1
	fi


	# This is a good place to monitor and purge large log sets
	ROS_LOG_SIZE=($(rosclean check))
	echo ROS Log Size: $ROS_LOG_SIZE
	# A "G" in the size indicates logs are over 1GB, so we purge
	if grep -q "G" <<< "$ROS_LOG_SIZE"; then
		echo "Purging ROS logs because they exceed 1GB"
		yes | rosclean purge
	fi


	ros_log_path=/mnt/nepi_storage/logs/ros_log
	if [[ -d "$ros_log_path" ]]; then
		echo "Clearing old logs in: ${ros_log_path}"
		sudo rm -r ${ros_log_path}/* 2>/dev/null
	fi
	rosclean purge -y
	sudo rm -r /root/.ros  2>/dev/null
	sudo rm -r /root/.cache  2>/dev/null
	sudo rm -r /home/.ros  2>/dev/null
	sudo rm -r /home/.cache  2>/dev/null

	sudo rm -r /opt/nepi/nepi/.ros 2>/dev/null
	sudo rm -r /opt/nepi/nepi/.cache  2>/dev/null
	
	sudo rm -r /home/${NEPI_USER}/.ros  2>/dev/null
	sudo rm -r /home/${NEPI_USER}/.cache  2>/dev/null
	sudo rm -r /home/${NEPI_USER}/.local/share/Trash/*


	lost_found_path='/mnt/nepi_storage/lost+found'
	if [[ -d "$lost_found_path" ]]; then
		echo "Clearing lost and found in: ${lost_found_path}"
		sudo rm -r ${lost_found_path}/* 2>/dev/null
	fi

	function run_script() {
		run_script=$1
		arg_1=""
		if [[ -n "$2" ]]; then
			arg_1=$2
		fi
		if [[ -n "$3" ]]; then
			arg_2=$3
		fi
		if [[ -f "${run_script}" ]]; then
			cd $NEPI_ETC_SCRIPTS 
			echo "Running ${run_script}"
			bash ${run_script} $arg_1 $arg_2
			wait
		else
			echo "Script file not found ${run_script}"
		fi
	}


	#####################################

	script_file=tune_ethernet_interfaces.py
	script_path=${NEPI_ETC_SCRIPTS}/${script_file}
	echo "Running script ${script_path}"
	sudo python3 $script_path

	script_file=nepi_system_sync.sh
	script_path=/mnt/nepi_config/system_cfg/etc/scripts/${script_file}
	if [[ -f $script_path ]]; then
		echo "Running script ${script_path}"
		run_script $script_path
	else
		script_path=${NEPI_ETC_SCRIPTS}/${script_file}
		echo "Running script ${script_path}"
		run_script $script_path
	fi


	LOAD_CONFIG=0
	script_file=update_sys_config.sh
	script_path=/mnt/nepi_config/system_cfg/etc/scripts/${script_file}
	if [[ -f $script_path ]]; then
		echo "Running script ${script_path}"
		run_script $script_path 
	else
		echo "Script not found ${script_path}"
	fi

	echo ""
	echo "Loading Updated NEPI System Config"
	source ${ETC_FOLDER}/load_system_config.sh
	if [[ "$?" -ne 0 ]]; then
		echo "ERROR! Failed to load system configuration values from ${ETC_FOLDER}/load_system_config.sh"
		return 1
	fi


	LOAD_CONFIG=0
	script_file=update_bash_config.sh
	script_path=/mnt/nepi_config/system_cfg/etc/scripts/${script_file}
	if [[ -f $script_path ]]; then
		echo "Running script ${script_path}"
		run_script $script_path
	else
		echo "Script not found ${script_path}"
	fi

	LOAD_CONFIG=0
	script_file=update_etc_users.sh
	script_path=/mnt/nepi_config/system_cfg/etc/scripts/${script_file}
	if [[ -f $script_path ]]; then
		echo "Running script ${script_path}"
		run_script $script_path $LOAD_CONFIG $ETC_USER_CONFIG_FILE
	else
		echo "Script not found ${script_path}"
	fi


	LOAD_CONFIG=0
	script_file=update_etc_ssh_keys.sh
	script_path=/mnt/nepi_config/system_cfg/etc/scripts/${script_file}
	if [[ -f $script_path ]]; then
		echo "Running script ${script_path}"
		run_script $script_path $LOAD_CONFIG
		echo "Authorizing NEPI SSH KEY ${NEPI_SSH_KEY}"
		nepiauthadd $NEPI_SSH_KEY
	else
		echo "Script not found ${script_path}"
	fi

	#########################################




	# # Check for and restore any broken config files, since that will cause roslaunch to fail
	# echo "Running pre-launch config file checks"
	# python /opt/nepi/nepi_engine/etc/nepi_env/fix_broken_cfg_file_links.py

	# ########################
	# echo ""
	# echo "Reloading Updated NEPI System Config"
	# source ${ETC_FOLDER}/load_system_config.sh
	# if [[ "$?" -ne 0 ]]; then
	# 	echo "ERROR! Failed to load system configuration values from ${ETC_FOLDER}/load_system_config.sh"
	# 	return 1
	# fi

	ROS1_PACKAGE=nepi_env
	echo "Running roslaunch ${ROS1_PACKAGE} ${ROS1_LAUNCH_FILE}"
	roslaunch ${ROS1_PACKAGE} ${ROS1_LAUNCH_FILE}
# fi
