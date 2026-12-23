#!/usr/bin/env python 
# coding=utf-8
# Interpreter and source encoding declarations.
# Resolve the Python interpreter through the environment.
# Declare UTF-8 source encoding.

# ROS library.
import rospy

# Import a module under an alias.
# Import a symbol from a module.

# Message types.
from std_msgs.msg import Bool
from std_msgs.msg import Int8
from std_msgs.msg import UInt8
from std_msgs.msg import Float32
from turtlesim.srv import Spawn

# Record the charger pose and publish navigation goals.
from geometry_msgs.msg import PoseStamped

# Navigation cancellation.
from actionlib_msgs.msg import GoalID

# RViz visualization.
from visualization_msgs.msg import Marker
from visualization_msgs.msg import MarkerArray

# Velocity command messages.
from geometry_msgs.msg import Twist

# Odometry messages.
from nav_msgs.msg import Odometry

# Navigation results.
from move_base_msgs.msg import MoveBaseActionResult

# Unused TF imports.
import tf, tf2_ros

# Keyboard input.
import sys, select, termios, tty

# Timing support.
import time

# Charger pose file I/O.
import json

import math
import os

# Charger pose file path.
json_file=os.environ.get('LUCSYS_CHARGER_POSITION_FILE', os.path.expanduser('~/.ros/lucsys/ros1/Charger_Position.json'))

# Terminal colors used by print_and_fixRetract.
RESET = '\033[0m'
RED   = '\033[1;31m'
GREEN = '\033[1;32m'
YELLOW= '\033[1;33m'
BLUE  = '\033[1;34m'
PURPLE= '\033[1;35m'
CYAN  = '\033[1;36m'

# Pi.
PI=3.1415926535897

# Read terminal settings for keyboard input.
settings = termios.tcgetattr(sys.stdin)
def getKey():
	'Read a key.'
	tty.setraw(sys.stdin.fileno())
	rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
	if rlist:
		key = sys.stdin.read(1)
	else:
		key = ''
	termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
	return key

def print_and_fixRetract(str):
	'Restore terminal formatting before printing callback output.'
	termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
	print(str)

class AutoRecharger():
	def __init__(self):
	 # Create the node.
		rospy.init_node("auto_recharger") 
		print_and_fixRetract('Automatic charging node start!')

		# Robot type, battery capacity/voltage, charging state/current, infrared state and pose.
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

		# Robot heading when navigation ends.
		self.nav_end_z=0
		self.start_turn = 0
		self.find_redsignal = 0

		# Number of infrared signals.
		self.red_count=0
		# Charging mode: 0 off, 1 navigation return, 2 controller-managed return.
		self.chargeflag=0
		# Last update timestamp.
		self.last_time=rospy.Time.now()
		# Infrared-loss time filter.
		self.lost_red_flag=rospy.Time.now()
		# Low-battery counter; thresholds are evaluated below.
		self.power_lost_count=0
		# One-shot low-battery trigger flag.
		self.lost_power_once=1
		# Charge-completion flag.
		self.charge_complete=0
		# Charge-completion flag.
		self.last_charge_complete=0
		# Latest charger pose.
		self.json_data=0
		# Whether to accept a navigation-completion callback.
		self.nav_end_rc_flag=0

		# Distance between the calibrated station pose and navigation goal, in metres.
		self.diff_point = 1.2

		# Heading offset in degrees.
		self.diff_angle = -15

		# Read the saved charger pose.
		with open(json_file,'r')as fp:
			self.json_data = json.load(fp)

  # Publish the navigation goal.
		self.Charger_Position_pub = rospy.Publisher("move_base_simple/goal", PoseStamped, queue_size=5)
		# Publish navigation cancellation.
		self.NavGoal_Cancel_pub = rospy.Publisher("move_base/cancel", GoalID, queue_size=5)
		# Publish station visualization markers.
		self.Charger_marker_pub   = rospy.Publisher('path_point', MarkerArray, queue_size = 100) 
		# Publish the charging-mode flag.
		self.Recharger_Flag_pub = rospy.Publisher("robot_recharge_flag", Int8, queue_size=5)
		# Use velocity commands to request docking when navigation is inactive.
		self.Cmd_vel_pub = rospy.Publisher("cmd_vel", Twist, queue_size=5)
		# Infrared docking speed publisher.
		# self.Red_Vel_pub = rospy.Publisher("red_vel", Twist, queue_size=5)
		# Publish multipoint navigation termination.
		self.Over_point_nav = rospy.Publisher("nav_over", Bool, queue_size=1)
		# Subscribe to battery voltage.
		self.Voltage_sub = rospy.Subscriber("PowerVoltage", Float32, self.Voltage_callback)
		# Subscribe to charging state.
		self.Charging_Flag_sub = rospy.Subscriber("robot_charging_flag", Bool, self.Charging_Flag_callback)
		# Subscribe to charging current.
		self.Charging_Current_sub = rospy.Subscriber("robot_charging_current", Float32, self.Charging_Current_callback)
		# Subscribe to infrared detection.
		self.RED_Flag_sub = rospy.Subscriber("robot_red_flag", UInt8, self.RED_Flag_callback)
		# Subscribe to charger pose updates.
		self.Charger_Position_Update_sub = rospy.Subscriber("charger_position_update", PoseStamped, self.Position_Update_callback)
		# Subscribe to navigation results.
		self.Goal_status_sub = rospy.Subscriber('/move_base/result', MoveBaseActionResult, self.Nav_Result_callback)
		# Subscribe to odometry.
		self.Odom_sub = rospy.Subscriber('/odom', Odometry, self.Odom_callback)

		# Create the service client.
		self.set_charge = rospy.ServiceProxy('/set_charge', Spawn)

		# Keyboard instructions.
		self.tips = 'Q/q: Navigate to the charger. E/e: Stop docking or charging. Ctrl+C: Exit.'

 # Check whether the topic exists.
	def check_topic(self,topic_name):
		topics = rospy.get_published_topics()
		for i in topics:
			if i[0] == topic_name:
				return True
		return False

 # Clear multipoint navigation.
	def clear_allNav(self):
		topic = Bool()
		topic.data=True
		for i in range(10):
			self.Over_point_nav.publish(topic)

 # Set the charging mode.
	def set_charge_mode(self,value,max_callcount=10):
 
		try:
			rospy.wait_for_service('/set_charge',timeout=2)  # Wait for the service.
		except rospy.ROSException as e:
			print_and_fixRetract(RED+'Cannot start automatic charging: service wait timed out. Check the chassis node.'+RESET)
			return

		state = None  # Service result.
		call_time = 0 # Count service-call retries.
		# max_callcount limits total service attempts, including the first call.
		while call_time < max_callcount and not rospy.is_shutdown():
			try:
				response = self.set_charge(x=value)
				state = response.name
			except rospy.ServiceException as e:
				state =  "false"

			if state=="true":
			 # Service succeeded; leave the loop.
				break
			else:
			 # Count the failed attempt.
				call_time = call_time + 1
				if call_time >= max_callcount:
					print_and_fixRetract(RED+'Repeated chassis communication failure. Check the chassis controller before starting charging.'+RESET)
					break
			time.sleep(0.1)
    

	def Pub_Charger_Position(self):
	 # Clear multipoint navigation before publishing the station goal.
		self.clear_allNav()

		# Mark this navigation goal as a charger approach.
		self.nav_end_rc_flag=1

		'Publish a goal using the latest charger pose.'
		nav_goal=PoseStamped()
		nav_goal.header.frame_id = 'map'
		nav_goal.header.stamp = rospy.Time.now()
		nav_goal.pose.position.x = self.json_data['p_x']
		nav_goal.pose.position.y = self.json_data['p_y']
		nav_goal.pose.orientation.z = self.json_data['orien_z']
		nav_goal.pose.orientation.w = self.json_data['orien_w']

		self.Charger_Position_pub.publish(nav_goal)
		self.Pub_Charger_marker(
		 self.json_data['p_x'], 
		 self.json_data['p_y'], 
		 self.json_data['orien_z'], 
		 self.json_data['orien_w'])

	def Pub_NavGoal_Cancel(self):
		'Cancel navigation.'
		topic=GoalID()
		self.NavGoal_Cancel_pub.publish(topic)

	def Pub_Charger_marker(self, p_x, p_y, o_z, o_w):
		'Publish goal visualization markers.'

		# Undo the navigation offset to display the station pose calibrated in RViz.
		# Heading offset.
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

		marker_shape  = Marker() # Create a marker.
		marker_shape.id = 0 # Assign the marker ID.
		marker_shape.header.frame_id = 'map' # Reference TF frame.
		marker_shape.type = marker_shape.ARROW # TEXT_VIEW_FACING: text always faces the viewer.
		marker_shape.action = marker_shape.ADD # Add the marker.
		marker_shape.scale.x = 0.5 # Marker dimensions.
		marker_shape.scale.y = 0.05 # Marker dimensions.
		marker_shape.scale.z = 0.05 # Marker dimensions; only z controls text height.
		marker_shape.color.a = 1 # Marker alpha.
		marker_shape.color.r = 1 # Red channel.
		marker_shape.color.g = 0 # Green channel.
		marker_shape.color.b = 0 # Blue channel.
		marker_shape.pose.position.x = p_x# Marker pose.
		marker_shape.pose.position.y = p_y # Marker pose.
		marker_shape.pose.position.z = 0.1 # msg.position.z: marker height.
		marker_shape.pose.orientation.z = o_z # Marker pose.
		marker_shape.pose.orientation.w = o_w # Marker pose.
		markerArray.markers.append(marker_shape) # Append the marker to the array.

		marker_string = Marker() # Create a marker.
		marker_string.id = 1 # Assign the marker ID.
		marker_string.header.frame_id = 'map' # Reference TF frame.
		marker_string.type = marker_string.TEXT_VIEW_FACING # Text always faces the viewer.
		marker_string.action = marker_string.ADD # Add the marker.
		marker_string.scale.x = 0.5 # Marker dimensions.
		marker_string.scale.y = 0.5 # Marker dimensions.
		marker_string.scale.z = 0.5 # Marker dimensions; only z controls text height.
		marker_string.color.a = 1 # Marker alpha.
		marker_string.color.r = 1 # Red channel.
		marker_string.color.g = 0 # Green channel.
		marker_string.color.b = 0 # Blue channel.
		marker_string.pose.position.x = p_x # Marker pose.
		marker_string.pose.position.y = p_y # Marker pose.
		marker_string.pose.position.z = 0.1 # msg.position.z: marker height.
		marker_string.pose.orientation.z = o_z # Marker pose.
		marker_string.pose.orientation.w = o_w # Marker pose.
		marker_string.text = 'Charger' # Marker text.
		markerArray.markers.append(marker_string) # Append the marker to the array.
		self.Charger_marker_pub.publish(markerArray) # Publish the MarkerArray for RViz.

	def Pub_Recharger_Flag(self,set_velflag=0):
		'Publish the charging-mode flag.'

		# Set charging mode.
		self.set_charge_mode(self.chargeflag)

		# Forward the flag when charging must be enabled before navigation.
		if set_velflag==1:
			topic=Int8()
			topic.data=self.chargeflag
			for i in range(10):
				self.Recharger_Flag_pub.publish(topic)

	def Voltage_callback(self, topic):
		'Update battery voltage.'
		self.robot['Voltage']=topic.data

	def Charging_Flag_callback(self, topic):
		'Update charging state.'
		if(self.robot['Charging']==0 and topic.data==1):
			print_and_fixRetract(GREEN+"Charging started!"+RESET)
		if(self.robot['Charging']==1 and topic.data==0):
			print_and_fixRetract(YELLOW+"Charging disconnected!"+RESET)
		self.robot['Charging']=topic.data

	def Charging_Current_callback(self, topic):
		'Update charging current.'
		self.robot['Charging_current']=topic.data
  
	def RED_Flag_callback(self, topic):
		self.red_count = topic.data
		'Update infrared station detection.'
		if self.robot['Charging']==0:
		 # Handle infrared loss during station approach.
			if topic.data==0 and self.robot['RED']==1:
				if(rospy.Time.now()-self.lost_red_flag).secs>=2:
					print_and_fixRetract(YELLOW+"Infrared signal lost."+RESET)
				self.lost_red_flag = rospy.Time.now()
 
   # Infrared detected.
			if topic.data==1 and self.robot['RED']==0:
				print_and_fixRetract(GREEN+"Infrared signal founded."+RESET)

		if topic.data>0:
			self.robot['RED']=1
		else:
			self.robot['RED']=0

  # Handle rotation while searching for infrared.
		if self.start_turn==1:
			if self.robot['RED']==1:
				self.find_redsignal = self.find_redsignal + 1 
				if self.find_redsignal>=60: # Stable detection for three seconds.
					self.find_redsignal = 0
					self.start_turn=0
					print_and_fixRetract(GREEN+'Infrared detected during rotation. Starting docking.'+RESET)
					vel_topic=Twist()
					self.Cmd_vel_pub.publish(vel_topic) # Stop motion.
					self.chargeflag=1 # Enable automatic charging.
					self.Pub_Recharger_Flag()
					self.nav_end_z = self.robot['Rotation_Z']
			else:
				self.find_redsignal = 0

	def Position_Update_callback(self, topic):
		'Update the charger pose in the JSON file.'
		position_dic={'p_x':0, 'p_y':0, 'orien_z':0, 'orien_w':0 }
		position_dic['p_x']=topic.pose.position.x
		position_dic['p_y']=topic.pose.position.y
		position_dic['orien_z']=topic.pose.orientation.z
		position_dic['orien_w']=topic.pose.orientation.w

		# Offset the calibrated station pose by diff_point (default 1.2 m) to form the navigation goal.
		tmp_yaw = math.atan2(2*(position_dic['orien_w']*position_dic['orien_z']),1-2*(position_dic['orien_z']**2))
		diff_x = math.cos(tmp_yaw)
		diff_y = math.sin(tmp_yaw)
		position_dic['p_x'] = position_dic['p_x'] + diff_x*self.diff_point
		position_dic['p_y'] = position_dic['p_y'] + diff_y*self.diff_point

		# Heading offset.
		tmp_angle = math.radians(self.diff_angle)
		new_yaw = (tmp_yaw+tmp_angle)/2
		position_dic['orien_z'] = math.sin(new_yaw)
		position_dic['orien_w'] = math.cos(new_yaw)

		# Save the latest charger pose.
		with open(json_file, 'w') as fp:
			json.dump(position_dic, fp, ensure_ascii=False)
			print_and_fixRetract("New charging pile position saved.")
  # Reload the latest charger pose.
		with open(json_file,'r')as fp:
			self.json_data = json.load(fp)
  # Publish updated station markers.
		self.Pub_Charger_marker(position_dic['p_x'], position_dic['p_y'], position_dic['orien_z'], position_dic['orien_w'])

 # Navigation result callback.
	def Nav_Result_callback(self, topic):
  
	 # Ignore cancelled goals, typically from multipoint navigation.
		if 'canceled' in topic.status.text:
			return

  # The goal is a charger approach.
		if self.nav_end_rc_flag == 1:
			self.nav_end_rc_flag = 0
			if 'Failed' in topic.status.text:
				print_and_fixRetract('Cannot navigate to the station. Check for obstacles nearby.')
				return
   
			if 'Aborting' in topic.status.text:
				print_and_fixRetract('Invalid station pose. Recalibrate the station.')
				return
   
			if 'oscillating' in  topic.status.text:
				print_and_fixRetract(YELLOW+'WARNING: Remove obstacles near the station.'+RESET)
				return

   # Start docking when infrared is available after navigation.
			if self.robot['RED']==1:
				print_and_fixRetract(GREEN+'Arrived at the station. Starting docking.'+RESET)
				# Enable automatic charging.
				self.chargeflag=1
				self.Pub_Recharger_Flag()

			else:
				self.lost_power_once=1 # Allow low-battery navigation again if the station was not found.
				if 'akm' in self.robot['car_mode']:
					print_and_fixRetract(YELLOW+'Charging station not found; automatic charging stopped.'+RESET)  
				else:
				 # Rotate to search for the station.
					print_and_fixRetract(YELLOW+'Station not found. Rotating to search for infrared.'+RESET)
					self.nav_end_z = self.robot['Rotation_Z']
					time.sleep(1)
					topic=Twist()
					topic.angular.z = 0.2
					self.Cmd_vel_pub.publish(topic) 
					self.start_turn = 1



	def Odom_callback(self, topic):
		'Update the robot pose.'
		self.robot['Rotation_Z']=topic.pose.pose.position.z  

	def Stop_Charge(self):
	 # Cancel navigation if returning to the station.
		self.Pub_NavGoal_Cancel() 
		self.nav_end_rc_flag=0
		self.lost_power_once=1
  
		# Switch to charging-off mode.
		self.chargeflag=0
		self.Pub_Recharger_Flag()
		# Publish zero velocity to stop the robot.
		topic=Twist()
		self.Cmd_vel_pub.publish(topic)
		# If charging, command the robot to leave the station.
		if self.robot['Charging']==1:
			topic=Twist()
			topic.linear.x = 0.1
			self.Cmd_vel_pub.publish(topic)

			# Motor response time depends on the chassis.
			if 'mini' in self.robot['car_mode'] or 'akm' in self.robot['car_mode']: 
				time.sleep(3)
			else:
				time.sleep(1)
			topic.linear.x = 0.0
			self.Cmd_vel_pub.publish(topic)

	def autoRecharger(self, key):
		'Keyboard charging control: navigation return or controller-only docking.'

		# While charging, check whether charging has completed.
		if self.robot['Charging']==1:
			if (self.robot['Type']=='Plus'and self.robot['Voltage']>25) or (self.robot['Type']=='Mini' and self.robot['Voltage']>12.5):
				self.charge_complete=self.charge_complete+1
			else:
				self.charge_complete=0

  # Navigate to the charger.
		if key=='q' or key=='Q':
		 # At least three infrared signals indicate alignment close enough to skip navigation.
			if self.red_count>=3:
				self.Pub_NavGoal_Cancel()
				self.clear_allNav()
				self.chargeflag=1
				self.Pub_Recharger_Flag()
				print_and_fixRetract('Strong infrared detected. Docking using infrared guidance.')
			else:
			 # Treat an existing navigation goal topic as an active navigation stack.
				if self.check_topic('/move_base/goal')==True:
					self.Pub_NavGoal_Cancel()
					self.Pub_Charger_Position() 
					print_and_fixRetract('Navigating to the charging station.')
				else:
					if self.robot['RED']==1:
						self.chargeflag=1
						self.Pub_Recharger_Flag()
						print_and_fixRetract('No navigation node detected. Docking using infrared.')
					else:
						print_and_fixRetract('No navigation node or infrared signal detected; cannot start docking.')

  # Disable automatic charging.
		elif key=='e' or key=='E':
			self.Stop_Charge()    
			print_and_fixRetract('Stopping docking or charging.')

		elif key=='p':
			# Reapply the current mode; do not select a new docking mode.
			self.set_charge_mode(self.chargeflag)

  # Start return navigation when voltage is low.
		if self.robot['Charging']==0:
			if (self.robot['Type']=='Plus'and self.robot['Voltage']<20) or (self.robot['Type']=='Mini' and self.robot['Voltage']<10):
				time.sleep(1)
				self.power_lost_count=self.power_lost_count+1 # Low-voltage filter.

				# More than five low-voltage samples.
				if self.power_lost_count>5 and self.lost_power_once==1:
					self.power_lost_count=0

					# Low battery while not docking: start return navigation.
					if self.chargeflag==0:
						self.Pub_NavGoal_Cancel() # Cancel navigation.
						# Check for the navigation node.
						if self.check_topic('/move_base/goal')==True:
							if 'akm' in self.robot['car_mode']:
								self.chargeflag=2 # Ackermann low-battery handling differs from other chassis types.
							else:
								self.chargeflag=1
							self.Pub_Recharger_Flag(1) # Forward the charging flag before starting navigation.
							self.Pub_Charger_Position()
							print_and_fixRetract(YELLOW+'Low battery detected. Returning to the station.'+RESET)
							self.lost_power_once=0
						else:
							if self.robot['RED']==1:
								self.chargeflag=1
								self.Pub_Recharger_Flag()
								print_and_fixRetract(YELLOW+'Low battery; no navigation node detected. Docking using infrared.'+RESET)
								self.lost_power_once=0 
							else:
								print_and_fixRetract(RED+'Low battery; no navigation node or infrared signal detected. Cannot start automatic charging.'+RESET)  
			else:
				self.power_lost_count=0  

  # Periodic task at 1 Hz.
		if (rospy.Time.now()-self.last_time).secs>=1:
		 # Publish the station marker.
			self.Pub_Charger_marker(
			 self.json_data['p_x'], 
			 self.json_data['p_y'], 
			 self.json_data['orien_z'], 
			 self.json_data['orien_w'])
			self.last_time=rospy.Time.now()

			# Display battery voltage and estimated charge time while charging.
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

   # For non-Ackermann chassis, rotate to search if no infrared is found after navigation.
			if self.start_turn == 1:
				if abs(self.robot['Rotation_Z']-self.nav_end_z)>2*PI:
					self.start_turn=0
					self.Stop_Charge()
					print_and_fixRetract(RED+'Rotation complete; station not found. Automatic charging stopped.'+RESET)

  # Check charge completion.
		if self.charge_complete>10:
			self.charge_complete=0
			if self.last_charge_complete!=0:
				self.last_charge_complete=0
				self.Stop_Charge()   
			print_and_fixRetract(GREEN+'Charging complete.'+RESET)#Charging complete
		self.last_charge_complete=self.charge_complete

if __name__ == '__main__':
	try:
		AutoRecharger=AutoRecharger() # Create the charging controller.
		print_and_fixRetract(AutoRecharger.tips)

		# Read parameters from the parameter server.
		AutoRecharger.robot['BatteryCapacity'] = rospy.get_param("/robot_BatteryCapacity", default="5000")
		AutoRecharger.robot['car_mode']        = rospy.get_param("/wheeltec_robot/car_mode",default='mini_mec')
		AutoRecharger.diff_point = rospy.get_param("~diff_point",default='1.2')
		AutoRecharger.diff_angle = rospy.get_param("~diff_angle",default='-15')

		if AutoRecharger.robot['car_mode'][0:4]!='mini':
			AutoRecharger.robot['Type'] = 'Plus'
		else:
			AutoRecharger.robot['Type'] = 'Mini'

		while  not rospy.is_shutdown():
			key = getKey() # Read a key; raw terminal mode affects output formatting.
			AutoRecharger.autoRecharger(key) # Run automatic charging control.
			if (key == '\x03'):
				topic=Twist()
				AutoRecharger.Cmd_vel_pub.publish(topic) # Publish zero velocity.
				AutoRecharger.chargeflag=0
				AutoRecharger.Pub_Recharger_Flag(1)# Disable automatic charging.
				print_and_fixRetract('Automatic charging stopped. Exiting.')#Auto charging quit
				break # Ctrl+C exits charging control.
  
	except rospy.ROSInterruptException:
		print_and_fixRetract('exception')
 
	finally:
		topic=Twist()
		AutoRecharger.Cmd_vel_pub.publish(topic) # Publish zero velocity.
		AutoRecharger.chargeflag=0
		AutoRecharger.Pub_Recharger_Flag(1)# Disable automatic charging and forward the flag to the velocity callback.
		# Restore terminal settings.
		termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
