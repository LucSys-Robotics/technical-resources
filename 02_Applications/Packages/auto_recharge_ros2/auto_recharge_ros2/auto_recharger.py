#!/usr/bin/env python3
# coding=utf-8
# 1. Interpreter declaration; 2. source encoding declaration.
# 1: env locates Python through the environment rather than assuming an installation in /usr/bin.
# 2: Python source uses UTF-8 by default; the source declares UTF-8 explicitly.

# Import ROS libraries.
import rclpy
from rclpy.node import Node
from nav2_simple_commander.robot_navigator import BasicNavigator,TaskResult
from rclpy.duration import Duration

# Variable definitions.
from std_msgs.msg import Bool
from std_msgs.msg import Int8
from std_msgs.msg import UInt8
from std_msgs.msg import Float32
from turtlesim.srv import Spawn

# Record the charger position and publish navigation goals.
from geometry_msgs.msg import PoseStamped

# RViz visualization.
from visualization_msgs.msg import Marker
from visualization_msgs.msg import MarkerArray

# cmd_vel topic data.
from geometry_msgs.msg import Twist

# Odometry topic support.
from nav_msgs.msg import Odometry

# Obtain navigation results.
# from move_base_msgs.msg import MoveBaseActionResult # ROS1

# Keyboard control.
import sys, select, termios, tty

# Delay/time support.
import time

# Read/write the charger-position file.
import json
import yaml

import math
import os

# Path to the charger-position file.
json_file=os.environ.get('LUCSYS_CHARGER_POSITION_FILE', '/home/wheeltec/wheeltec_ros2/src/auto_recharge_ros2/Charger_Position.json')
yaml_file=os.environ.get('LUCSYS_CHARGER_CONFIG_FILE', '/home/wheeltec/wheeltec_ros2/src/auto_recharge_ros2/robot_info.yaml')
# print_and_fixRetract support for colored terminal output.
RESET = '\033[0m'
RED   = '\033[1;31m'
GREEN = '\033[1;32m'
YELLOW= '\033[1;33m'
BLUE  = '\033[1;34m'
PURPLE= '\033[1;35m'
CYAN  = '\033[1;36m'

# Pi.
PI=3.1415926535897

if os.name == 'nt':
    import msvcrt
else:
    import termios
    import tty

settings = None
if os.name != 'nt' and sys.stdin.isatty():
	settings = list(termios.tcgetattr(sys.stdin))

def get_key(settings):
	if os.name == 'nt':
		return msvcrt.getch().decode('utf-8')
	if sys.stdin.isatty():
		tty.setraw(sys.stdin.fileno())
	rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
	if rlist:
		key = sys.stdin.read(1)
	else:
		key = ''
	if sys.stdin.isatty():
		termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
	return key

def print_and_fixRetract(str):
	global settings
	'Correct the terminal indentation caused by keyboard handling when callbacks use print().'
	if sys.stdin.isatty():
		termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
	print(str)

class AutoRecharger(Node):
	def __init__(self):

        # Create the node.
		super().__init__("auto_recharger")

		print_and_fixRetract('Automatic charging node start!')

        # Robot state: type, battery capacity/voltage, charging state/current, IR state and recorded pose.
		self.robot = {
        'Type':'Plus',
        'BatteryCapacity':5000,
        'Voltage':25,
        'Charging':0,
        'Charging_current':0,
        'RED':0,
        'Rotation_Z':0,
        'car_mode':'mini_mec'
        }

        # Record the robot's yaw when navigation finishes.
		self.nav_end_z=0
		self.start_turn = 0
		self.find_redsignal = 0

		# Number of IR signals.
		self.red_count=0
		# Automatic charging mode: 0 disabled, 1 navigation return, 2 charging-equipment-controlled return.
		self.chargeflag=0
		# Robot timestamp variables.
		self.last_time= self.get_clock().now()
		# Second time filter for lost IR signals.
		self.lost_red_flag=self.get_clock().now()
		# Low-battery counter (source thresholds below 12.5 or 25).
		self.power_lost_count=0
		# One-shot low-battery detection flag.
		self.lost_power_once=1
		# Charging-complete flag.
		self.charge_complete=0
		# Charging-complete flag.
		self.last_charge_complete=0
		# Latest charger-position data.
		self.json_data=0
		# Whether to monitor navigation completion.
		self.star_getNav_Feedback_Flag=0

		# Linear offset between the user-marked point and navigation goal, in meters.
		self.diff_point = 1.2

		# Angular offset.
		self.diff_angle = -15

		self.nav_controller =  BasicNavigator()

		# Read the charger position saved in JSON.
		with open(json_file,'r')as fp:
			self.json_data = json.load(fp)

		self.robot_security_off_pub = self.create_publisher(Int8,'/chassis_security',   10)

		# Create the charger-position marker publisher.
		self.Charger_marker_pub   = self.create_publisher(MarkerArray,'/goal_marker',   10)

		# Create the automatic-return task flag publisher.
		self.Recharger_Flag_pub = self.create_publisher(Int8,"robot_recharge_flag",  5)

		# Use the velocity topic to request automatic return when navigation is not running.
		self.Cmd_vel_pub = self.create_publisher(Twist,"/cmd_vel",  5)

		# Subscribe to robot battery voltage.
		self.Voltage_sub = self.create_subscription(Float32, "PowerVoltage", self.Voltage_callback,10)

		# Subscribe to charging-state feedback.
		self.Charging_Flag_sub = self.create_subscription(Bool, "robot_charging_flag",self.Charging_Flag_callback,10)

		# Subscribe to charging-current feedback.
		self.Charging_Current_sub = self.create_subscription(Float32,"robot_charging_current",  self.Charging_Current_callback,10)

		# Subscribe to IR-detection feedback.
		self.RED_Flag_sub = self.create_subscription(UInt8,"robot_red_flag",  self.RED_Flag_callback,10)

		# Subscribe to charger-position updates.
		self.Charger_Position_Update_sub = self.create_subscription( PoseStamped,"/charger_position_update", self.Position_Update_callback,10)

		# Subscribe to odometry.
		self.Odom_sub = self.create_subscription(Odometry, '/odom', self.Odom_callback,10)

		# Create the service client.
		self.set_charge = self.create_client(Spawn,'/set_charge')

		self.server_set_state = None
		self.wait_server_done = None
		# Keyboard-control instructions.
		self.tips = """
使用下面按键使用自动回充功能.       Press below Key to AutoRecharger.
Q/q:开启自动回充.                   Q/q:Start Navigation to find charger.
E/e:停止自动回充.                   E/e:Stop find charger.
Ctrl+C/c:关闭自动回充功能并退出.    Ctrl+C/c:Quit the program.
可使用话题"charger_position_update"更新充电桩的位置.
		"""
	def wait_server_callback(self,res):
		self.wait_server_done = 1
		response = res.result()
		self.server_set_state = response.name

	# Set the automatic-return state.
	def set_charge_mode(self,value,max_callcount=10):
		# Do not call this service-waiting routine from a callback; it can deadlock.
		try:
			if not self.set_charge.wait_for_service(2):
				raise TimeoutError("Service call time out")

		except TimeoutError as e:
			print_and_fixRetract(RED+'自动回充状态设置失败.原因:等待服务超时,请确认底盘节点是否被开启.'+RESET)
			return

		state = None  # Call result.
		call_time = 0 # Count retries after failed calls.
		if round(value)==1 or round(value)==2:
			print("正在开启自动回充功能,等待响应,请确保底盘节点已开启...")
		else:
			print("正在关闭自动回充功能,等待响应,请确保底盘节点已开启...")
		while True:
			try:
				req = Spawn.Request()
				req.x = float(value)
				self.set_charge.call_async(req).add_done_callback(self.wait_server_callback)

				# Wait repeatedly for the response.
				while True:
					rclpy.spin_once(self)
					if self.wait_server_done==1:
						self.wait_server_done = 0
						break
				# Print the result.
				state = self.server_set_state

			except Exception  as e:
				print(e)
				state =  "false"

			if state=="true":
				self.server_set_state = None
				print("回充状态设置成功.")
				# Exit the loop when the call succeeds.
				break
			else:
				# Count failures.
				call_time = call_time + 1
				if call_time>max_callcount:
					print_and_fixRetract(RED+'尝试与底盘通信多次失败,无法开启自动回充功能,请检查底层设备是否正确.'+RESET)
					self.server_set_state = None
					break

			time.sleep(0.5)


	def Pub_Charger_Position(self):
		'Publish a navigation goal using the latest charger position.'
		# Start monitoring navigation results.
		self.star_getNav_Feedback_Flag=1

		nav_goal=PoseStamped()
		nav_goal.header.frame_id = 'map'
		nav_goal.header.stamp = self.get_clock().now().to_msg()
		nav_goal.pose.position.x = self.json_data['p_x']
		nav_goal.pose.position.y = self.json_data['p_y']
		nav_goal.pose.orientation.z = self.json_data['orien_z']
		nav_goal.pose.orientation.w = self.json_data['orien_w']

		# Publish charger-position visualization.
		self.Pub_Charger_marker(
			self.json_data['p_x'],
			self.json_data['p_y'],
			self.json_data['orien_z'],
			self.json_data['orien_w'])

		# Navigate to the charger.
		self.nav_controller.goToPose(nav_goal)

	def Pub_NavGoal_Cancel(self):
		'Cancel navigation.'
		# Navigation was canceled; stop monitoring its result.
		self.star_getNav_Feedback_Flag = 0
		self.nav_controller.cancelTask()

	def Pub_Charger_marker(self, p_x, p_y, o_z, o_w):
		'Publish goal visualization.'

		# The stored charger position is offset; convert back to the point marked in RViz for visualization.
		# Angular offset.
		tmp_yaw = math.atan2(2*(o_w*o_z),1-2*(o_z**2))
		tmp_angle = math.radians(-self.diff_angle)
		new_yaw = (tmp_yaw+tmp_angle)/2
		o_z = math.sin(new_yaw)
		o_w = math.cos(new_yaw)

		tmp_yaw = math.atan2(2*(o_w*o_z),1-2*(o_z**2))
		diff_x = math.cos(tmp_yaw)
		diff_y = math.sin(tmp_yaw)
		p_x = p_x - diff_x*self.diff_point
		p_y = p_y - diff_y*self.diff_point

		markerArray = MarkerArray()

		marker_shape  = Marker() # Create the marker object.
		marker_shape.id = 0 # Assign the required ID.
		marker_shape.header.frame_id = 'map' # TF frame used as the origin.
		marker_shape.type = Marker.ARROW # TEXT_VIEW_FACING: text always faces the screen.
		marker_shape.action = Marker.ADD # Add the marker.
		marker_shape.scale.x = 0.5 # Marker size.
		marker_shape.scale.y = 0.05 # Marker size.
		marker_shape.scale.z = 0.05 # For text markers, only the Z size is effective.
		marker_shape.pose.position.x = p_x# Text position.
		marker_shape.pose.position.y = p_y # Text position.
		marker_shape.pose.position.z = 0.1 # msg.position.z: text position.
		marker_shape.pose.orientation.z = o_z # Text position.
		marker_shape.pose.orientation.w = o_w # Text position.
		marker_shape.color.r = 1.0 # Text red color channel.
		marker_shape.color.g = 0.0 # Text green color channel.
		marker_shape.color.b = 0.0 # Text blue color channel.
		marker_shape.color.a = 1.0 # Text opacity.
		markerArray.markers.append(marker_shape) # Append the element to the array.

		marker_string = Marker() # Create the marker object.
		marker_string.id = 1 # Assign the required ID.
		marker_string.header.frame_id = 'map' # TF frame used as the origin.
		marker_string.type = Marker.TEXT_VIEW_FACING # Screen-facing text format.
		marker_string.action = Marker.ADD # Add the marker.
		marker_string.scale.x = 0.5 # Marker size.
		marker_string.scale.y = 0.5 # Marker size.
		marker_string.scale.z = 0.5 # For text markers, only the Z size is effective.
		marker_string.color.a = 1.0 # Text opacity.
		marker_string.color.r = 1.0 # Text red color channel.
		marker_string.color.g = 0.0 # Text green color channel.
		marker_string.color.b = 0.0 # Text blue color channel.
		marker_string.pose.position.x = p_x # Text position.
		marker_string.pose.position.y = p_y # Text position.
		marker_string.pose.position.z = 0.1 # msg.position.z: text position.
		marker_string.pose.orientation.z = o_z # Text position.
		marker_string.pose.orientation.w = o_w # Text position.
		marker_string.text = 'Charger' # Text content.
		markerArray.markers.append(marker_string) # Append the element to the array.
		self.Charger_marker_pub.publish(markerArray) # Publish markerArray for RViz visualization.

	def Pub_Recharger_Flag(self,set_velflag=0):
		'Publish the automatic-return enabled flag.'
		topic=Int8()
		topic.data=self.chargeflag
		for i in range(10):
			self.Recharger_Flag_pub.publish(topic)

		topic=Twist()
		for i in range(5):
			self.Cmd_vel_pub.publish(topic)
			time.sleep(0.1)

	# def Pub_Recharger_Flag(self,set_velflag=0):
	# Publish the automatic-return enabled flag (commented-out routine).

    # Case where automatic return is enabled before navigation.
	# 	if set_velflag==1:
	# 		topic=Int8()
	# 		topic.data=self.chargeflag
	# 		for i in range(10):
	# 			self.Recharger_Flag_pub.publish(topic)

	# 	self.set_charge_mode(self.chargeflag)

	def Voltage_callback(self, topic):
		'Update battery-voltage state.'
		self.robot['Voltage']=topic.data

	def Charging_Flag_callback(self, topic):
		'Update charging state.'
		if(self.robot['Charging']==0 and topic.data==1):
			print_and_fixRetract(GREEN+"Charging started!"+RESET)
		if(self.robot['Charging']==1 and topic.data==0):
			print_and_fixRetract(YELLOW+"Charging disconnected!"+RESET)
		self.robot['Charging']=topic.data

	def Charging_Current_callback(self, topic):
		'Update charging-current data.'
		self.robot['Charging_current']=topic.data

	def RED_Flag_callback(self, topic):
		self.red_count = topic.data
		'Update whether charger IR signals have been detected.'
		if self.robot['Charging']==0:
			# When IR disappears during navigation-to-charger mode.
			if topic.data==0 and self.robot['RED']==1:
				if((self.get_clock().now()-self.lost_red_flag).to_msg()).sec>=2:
					print_and_fixRetract(YELLOW+"Infrared signal lost."+RESET)
				self.lost_red_flag = self.get_clock().now()

			# IR signal detected.
			if topic.data==1 and self.robot['RED']==0:
				print_and_fixRetract(GREEN+"Infrared signal founded."+RESET)

		if topic.data>0:
			self.robot['RED']=1
		else:
			self.robot['RED']=0

		# Logic for rotating to search for IR.
		if self.start_turn==1:
			if self.robot['RED']==1:
				self.find_redsignal = self.find_redsignal + 1
				# print(self.find_redsignal)
				# if self.find_redsignal>=3: require stable detection for a period (inactive example).
				# 	self.find_redsignal = 0
				# 	self.start_turn=0
				# Inactive diagnostic: IR found while rotating; begin docking and charging.
				# 	vel_topic=Twist()
				# self.Cmd_vel_pub.publish(vel_topic): stop motion (inactive example).
				# self.chargeflag=1: enable automatic return (inactive example).
				# 	self.Pub_Recharger_Flag()
			else:
				self.find_redsignal = 0

	def Position_Update_callback(self, topic):
		'Update the charger position in JSON.'
		position_dic={'p_x':0, 'p_y':0, 'orien_z':0, 'orien_w':0 }
		position_dic['p_x']=topic.pose.position.x
		position_dic['p_y']=topic.pose.position.y
		position_dic['orien_z']=topic.pose.orientation.z
		position_dic['orien_w']=topic.pose.orientation.w

		# Offset the user-calibrated charger point forward by 1.2 meters for the navigation goal.
		tmp_yaw = math.atan2(2*(position_dic['orien_w']*position_dic['orien_z']),1-2*(position_dic['orien_z']**2))
		diff_x = math.cos(tmp_yaw)
		diff_y = math.sin(tmp_yaw)
		position_dic['p_x'] = position_dic['p_x'] + diff_x*self.diff_point
		position_dic['p_y'] = position_dic['p_y'] + diff_y*self.diff_point

		# Angular offset.
		tmp_angle = math.radians(self.diff_angle)
		new_yaw = (tmp_yaw+tmp_angle)/2
		position_dic['orien_z'] = math.sin(new_yaw)
		position_dic['orien_w'] = math.cos(new_yaw)

		# Save the latest charger position to JSON.
		with open(json_file, 'w') as fp:
			json.dump(position_dic, fp, ensure_ascii=False)
			print_and_fixRetract("New charging pile position saved.")
		# Update the latest charger-position data.
		with open(json_file,'r')as fp:
			self.json_data = json.load(fp)

		# Publish the updated charger position.
		# self.Pub_Charger_marker(position_dic['p_x'], position_dic['p_y'], position_dic['orien_z'], position_dic['orien_w'])

	# Navigation-result subscription callback (inactive example).
	# def Nav_Result_callback(self, topic):

	# Canceled target, commonly during multi-point navigation.
	# 	if 'canceled' in topic.status.text:
	# 		return

	# The navigation goal is the charger position.
	# 	if self.nav_end_rc_flag == 1:
	# 		self.nav_end_rc_flag = 0
	# 		if 'Failed' in topic.status.text:
	# Inactive diagnostic: cannot navigate to charger; check for obstacles nearby.
	# 			return

	# 		if 'Aborting' in topic.status.text:
	# Inactive diagnostic: abnormal charger-position data; recalibrate.
	# 			return

	# 		if 'oscillating' in  topic.status.text:
	# Inactive warning: remove obstacles near the charger.
	# 			return

	# Enable automatic return after reaching the charger, or if navigation fails but IR is present.
	# 		if self.robot['RED']==1:
	# Inactive diagnostic: reached charger position; begin docking and charging.
	# Enable automatic return.
	# 			self.chargeflag=1
	# 			self.Pub_Recharger_Flag()

	# 		else:
	# self.lost_power_once=1: re-enable low-battery navigation if the charger was not found (inactive example).
	# 			if 'akm' in self.robot['car_mode']:
	# Inactive diagnostic: charger not found; automatic return stopped.
	# 			else:
	# Enable automatic return and rotate once to search for the charger.
	# Inactive diagnostic: charger not found; rotate to search for IR.
	# 				time.sleep(1)
	# 				topic=Twist()
	# 				topic.angular.z = 0.2
	# 				self.Cmd_vel_pub.publish(topic)
	# 				self.start_turn = 1
	# 				self.nav_end_z = self.robot['Rotation_Z']



	def Odom_callback(self, topic):
		"Update the robot's current pose."
		self.robot['Rotation_Z']=topic.pose.pose.position.z

	def Stop_Charge(self):
		# Cancel navigation when in navigation-return mode.
		self.Pub_NavGoal_Cancel()

		# Stop monitoring navigation results.
		self.star_getNav_Feedback_Flag = 0

		self.lost_power_once=1

		# Switch to charging-return-disabled mode.
		self.chargeflag=0
		self.Pub_Recharger_Flag()
		# Publish zero velocity to stop robot motion.
		topic=Twist()
		self.Cmd_vel_pub.publish(topic)
		# If charging, command the robot to leave the charger.
		if self.robot['Charging']==1:
			topic=Twist()
			topic.linear.x = 0.1
			for i in range(10):
				self.Cmd_vel_pub.publish(topic)
				time.sleep(0.1)

			topic.linear.x = 0.0
			for i in range(5):
				self.Cmd_vel_pub.publish(topic)
				time.sleep(0.1)
			self.Cmd_vel_pub.publish(topic)

	def autoRecharger(self, key):
		'Keyboard-controlled return: mode 1 navigates toward the charger; mode 2 uses the charging equipment alone to search/dock.'
		# While charging, check whether charging is complete.
		if self.robot['Charging']==1:
			if (self.robot['Type']=='Plus'and self.robot['Voltage']>25) or (self.robot['Type']=='Mini' and self.robot['Voltage']>12.5):
				self.charge_complete=self.charge_complete+1
			else:
				self.charge_complete=0

		# Use navigation to locate the charger.
		if key=='q' or key=='Q':
			# With at least three IR signals, the source assumes near-alignment and skips navigation.
			if self.red_count>=3:
				self.Pub_NavGoal_Cancel()
				self.chargeflag=1
				self.Pub_Recharger_Flag()
				print_and_fixRetract('已捕获到高强度红外信号,使用红外信号对接.(High-intensity infrared signals have been captured and are docked using infrared signals.)')
			else:
				self.Pub_Charger_Position()
				print_and_fixRetract('开始导航到充电桩位置.(Start navigating to the charging post location.)')

		# Disable automatic return.
		elif key=='e' or key=='E':
			print_and_fixRetract('停止寻找充电桩或停止充电.(Stop finding charging pile or charging.)')
			self.Stop_Charge()

		# For testing.
		elif key=='t' or key=='T':
			self.set_charge_mode(1)
		elif key=='y' or key=='Y':
			self.set_charge_mode(0)

		# Trigger navigation return when voltage is too low.
		if self.robot['Charging']==0:
			if (self.robot['Type']=='Plus'and self.robot['Voltage']<20) or (self.robot['Type']=='Mini' and self.robot['Voltage']<10):
				time.sleep(1)
				self.power_lost_count=self.power_lost_count+1 # Low-voltage filtering.

				# Low-voltage state detected more than five times.
				if self.power_lost_count>5 and self.lost_power_once==1:
					self.power_lost_count=0

					# If battery is low and return mode is inactive, start navigation to charge.
					if self.chargeflag==0:
						self.Pub_NavGoal_Cancel() # Cancel navigation.

						if 'akm' in self.robot['car_mode']:
							self.chargeflag=2
						else:
							self.chargeflag=1
						self.Pub_Recharger_Flag(1) # Propagate the flag when automatic return must start before navigation.
						self.Pub_Charger_Position()
						print_and_fixRetract(YELLOW+'检测到电池电量低,即将导航到充电桩进行充电.(Detects low battery level and will navigate to a charging station for charging.)'+RESET)
						self.lost_power_once=0

			else:
				self.power_lost_count=0

		# Loop task at 1 Hz (inactive example).
		if ((self.get_clock().now()-self.last_time).to_msg()).sec>=1:
			# Publish the charger-position topic.
			self.Pub_Charger_marker(
				self.json_data['p_x'],
				self.json_data['p_y'],
				self.json_data['orien_z'],
				self.json_data['orien_w'])
			self.last_time=self.get_clock().now()


			# Navigation results must be monitored.
			res = None
			nav_feedback = None
			if self.star_getNav_Feedback_Flag==1:
				# Wait for navigation to finish.
				if self.nav_controller.isTaskComplete()==True:
					self.star_getNav_Feedback_Flag = 0 # Navigation finished; stop monitoring.
					res = self.nav_controller.getResult()
					if res==TaskResult.SUCCEEDED:
						print("已到达目标点.")
						if self.robot['RED']==1:
							# Goal reached successfully; enable automatic return.
							print("发现红外信号,开启对接功能.")
							self.chargeflag=1
							self.Pub_Recharger_Flag()
						else:
							print('未发现红外信号,开始自转寻找.')
							self.nav_end_z = self.robot['Rotation_Z']
							self.start_turn=1 # No IR signal: rotate the robot.
							topic=Twist()
							topic.angular.z = 0.2
							self.Cmd_vel_pub.publish(topic)

					# Navigation was canceled.
					elif res==TaskResult.CANCELED:
						print_and_fixRetract('nav was canceled.')

					elif res==TaskResult.FAILED:
						# Navigation failed: a new RViz goal may have replaced it, or no route could be planned.
						print_and_fixRetract('goal failed.')
				else:
					# Get feedback.
					nav_feedback = self.nav_controller.getFeedback()
					if nav_feedback!=None:
						if nav_feedback.distance_remaining < 0.2 and Duration.from_msg(nav_feedback.navigation_time) > Duration(seconds=120.0):
							print_and_fixRetract('长时间无法到达目标点,导航已取消')
							self.Pub_NavGoal_Cancel()
							if self.robot['RED']==1:
								self.chargeflag=1
								self.Pub_Recharger_Flag()
					else:
						pass

			# Print battery voltage and elapsed charging time while charging.
			if self.robot['Charging']==1:
				self.lost_power_once=1
				percent=0
				percen_form=0
				if self.robot['Type']=='Plus':
					percent= (self.robot['Voltage']-20)/5
					percent_form=format(percent, '.0%')
				if self.robot['Type']=='Mini':
					percent= (self.robot['Voltage']-10)/2.5
					percent_form=format(percent, '.0%')
				print_and_fixRetract("Robot is charging.")
				print_and_fixRetract("Robot battery: "+str(round(self.robot['Voltage'], 2))+"V = "+str(percent_form)+
									 ", Charging current: "+str(round(self.robot['Charging_current'], 2))+"A.")
				mAh_time=0
				try:
					mAh_time=1/self.robot['Charging_current']/1000
				except ZeroDivisionError:
					pass
				left_battery=round(self.robot['BatteryCapacity']*percent, 2)
				if percent<1:
					need_charge_battery=self.robot['BatteryCapacity']-left_battery
					need_percent_form=format(1-percent, '.0%')
					print_and_fixRetract(str(self.robot['BatteryCapacity'])+"mAh*"+str(need_percent_form)+"="+str(need_charge_battery)+"mAh need to be charge, "+
										 "cost "+str(round(need_charge_battery*mAh_time, 2))+" hours.")
				else:
					print_and_fixRetract(GREEN+"Robot battery is full."+RESET)
				print_and_fixRetract("\n")

		 # Evaluate rotation-based IR search.
		if self.find_redsignal>=3:
			self.find_redsignal = 0
			self.start_turn=0
			print_and_fixRetract(GREEN+'已通过自转发现红外信号,开始对接充电.(Infrared signals have been detected by rotation. Docking and charging has begun.)'+RESET)
			vel_topic=Twist()
			self.Cmd_vel_pub.publish(vel_topic) # Stop motion.
			self.chargeflag=1 # Enable automatic return.
			self.Pub_Recharger_Flag()

        # For non-Ackermann models, rotate once if no IR is detected at the navigation destination.
		if self.start_turn == 1:
			if abs(self.robot['Rotation_Z']-self.nav_end_z)>2*PI:
				self.start_turn=0
				self.Stop_Charge()
				print_and_fixRetract(RED+'自转已完成,无法找到充电桩位置,已停止自动回充.(Rotation completed, unable to locate charging station, automatic recharging has been stopped.)'+RESET)

		# Determine whether charging is complete.
		if self.charge_complete>10:
			self.charge_complete=0
			if self.last_charge_complete!=0:
				self.last_charge_complete=0
				self.Stop_Charge()
			print_and_fixRetract(GREEN+'充电已完成.(Chrge complete.)'+RESET)#Charging complete
		self.last_charge_complete=self.charge_complete


def main():
	rclpy.init()
	try:
		autorecharger=AutoRecharger() # Create the automatic-return object.

		print_and_fixRetract("请开启导航功能,正在等待导航激活...(Wait for navigation now...)")
		autorecharger.nav_controller.waitUntilNav2Active()
		print_and_fixRetract(autorecharger.tips)

		tmp_sec = Int8()
		tmp_sec.data = 1
		tmp_vel = Twist()
		autorecharger.robot_security_off_pub.publish(tmp_sec)
		autorecharger.Cmd_vel_pub.publish(tmp_vel)

		# Initialize parameters.
		autorecharger.declare_parameter('robot_BatteryCapacity',5000)
		autorecharger.declare_parameter('car_mode',"mini_mec")
		autorecharger.declare_parameter('diff_point',1.2)
		autorecharger.declare_parameter('diff_angle',-15)

		# Read parameters.
		with open(yaml_file,'r') as file:
			params = yaml.safe_load(file)

		# Assign parameters.
		autorecharger.robot['BatteryCapacity'] = params['robot_info']['BatteryCapacity']
		autorecharger.robot['car_mode']        = params['robot_info']['car_mode']
		autorecharger.diff_point = params['robot_info']['diff_point']
		autorecharger.diff_angle = params['robot_info']['diff_angle']

		if autorecharger.robot['car_mode'][0:4]!='mini':
			autorecharger.robot['Type'] = 'Plus'
		else:
			autorecharger.robot['Type'] = 'Mini'

		while rclpy.ok():
			key = get_key(settings) # Read a key; the original terminal handling can affect printed indentation.
			autorecharger.autoRecharger(key) # Start automatic return.
			rclpy.spin_once(autorecharger)
			if (key == '\x03'):
				topic=Twist()
				autorecharger.Cmd_vel_pub.publish(topic) # Publish zero velocity.
				autorecharger.chargeflag=0
				autorecharger.Pub_Recharger_Flag()# Disable automatic return.
				print_and_fixRetract('自动回充功能已关闭.(Quit AutoRecharger.)')#Auto charging quit
				break # Ctrl+C exits automatic return.

	except Exception as e:
		print_and_fixRetract(e)

	finally:
		topic=Twist()
		autorecharger.Cmd_vel_pub.publish(topic) # Publish zero velocity.
		autorecharger.chargeflag=0
		autorecharger.Pub_Recharger_Flag()# Disable automatic return and propagate the flag to the cmd_vel callback.
		# Restore terminal attributes.
		termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)

	print('over.')
