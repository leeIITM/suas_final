#!/usr/bin/env python3
import rospy
import time
from std_msgs.msg import String, Bool, Empty
from mavros_msgs.srv import (
    WaypointPush, CommandHome, SetMode, CommandBool, CommandTOL, WaypointClear
)
from mavros_msgs.msg import WaypointReached, Waypoint

class SimulationLap:
    def __init__(self):
        rospy.init_node("waypoint_simulation")
        # rospy.set_param('waypoint_lap_path',"/home/vivek/uav_test/coordinates/lap_waypoints.txt")
        # if rospy.has_param('waypoint_lap_path'):
        #     self.waypoint_lap_path = rospy.get_param('waypoint_lap_path')
        # else:
        #     rospy.logwarn("Parameter 'waypoint_lap_path' not found on the parameter server.")
        # self.waypoint_lap_path = rospy.get_param('waypoint_lap_path')
        
        # Wait for services
        rospy.wait_for_service("/mavros/cmd/set_home")
        rospy.wait_for_service("/mavros/mission/clear")
        rospy.wait_for_service("/mavros/mission/push")
        rospy.wait_for_service("/mavros/set_mode")
        rospy.wait_for_service("/mavros/cmd/arming")
        rospy.wait_for_service("/mavros/cmd/takeoff")

        
        self.waypoints_reached = 0
        self.total_waypoints = 9

        # Create service proxies
        self.set_home_client = rospy.ServiceProxy("/mavros/cmd/set_home", CommandHome)
        self.clear_way_client = rospy.ServiceProxy("/mavros/mission/clear", WaypointClear)
        self.set_way_client = rospy.ServiceProxy("/mavros/mission/push", WaypointPush)
        self.set_mode_client = rospy.ServiceProxy("/mavros/set_mode", SetMode)
        self.arm_client = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.takeoff_client = rospy.ServiceProxy("/mavros/cmd/takeoff", CommandTOL)

        # Waypoint Tracking
        
        rospy.Subscriber("/task_command", String, self.task_command_callback)
        self.task_status_pub = rospy.Publisher("/task_status", Bool, queue_size=1)

      

    def waypoint_reached_callback(self, msg):
        rospy.loginfo(f"Waypoint index {msg.wp_seq} reached.")
        self.waypoints_reached += 1 
        self.total_wayoints= 9
         # Increment the reached waypoint counter
        if self.waypoints_reached==self.total_waypoints and self.cmd == "simulation_lap":
            self.complete_task()
    def complete_task(self):
        """Method to complete the task and publish completion status"""
        try:
            rospy.loginfo("Simulation completed, task finished.")
            self.task_status_pub.publish(True)
            #while not rospy.is_shutdown():
                #time.sleep(1)
        except Exception as e:
            rospy.logwarn("Task is already completed.")
    
    def task_command_callback(self, msg):
        self.cmd= msg.data
        """Handle task command"""
        if self.cmd == "simulation_lap":
            rospy.Subscriber('/mavros/mission/reached', WaypointReached, self.waypoint_reached_callback)
            rospy.loginfo("Simulation status recieved")
            self.run_simulation()
            #self.task_status_pub.publish(True)
            

    def set_home(self, latitude, longitude, altitude):
        try:
            self.set_home_client(latitude=latitude, longitude=longitude, altitude=altitude)
            rospy.loginfo("Home position set successfully.")
        except rospy.ServiceException as e:
            rospy.logerr(f"Failed to set home position: {e}")

    def clear_waypoints(self):
        try:
            self.clear_way_client()
            rospy.loginfo("Cleared all waypoints.")
        except rospy.ServiceException as e:
            rospy.logerr(f"Failed to clear waypoints: {e}")

    def push_waypoints(self, waypoints):
        waypoint_list = []
        for idx, (lat, lon, alt) in enumerate(waypoints):
            wp = Waypoint()
            wp.command = 16
            wp.is_current = (idx == 0)
            wp.autocontinue = True
            wp.x_lat = lat
            wp.y_long = lon
            wp.z_alt = alt
            waypoint_list.append(wp)

        try:
            self.set_way_client(start_index=0, waypoints=waypoint_list)
            rospy.loginfo("Waypoints pushed successfully.")
        except rospy.ServiceException as e:
            rospy.logerr(f"Failed to push waypoints: {e}")

    def set_mode(self, mode):
        try:
            self.set_mode_client(0, mode)
            rospy.loginfo(f"Mode set to {mode}.")
        except rospy.ServiceException as e:
            rospy.logerr(f"Failed to set mode: {e}")

    def arm_vehicle(self):
        try:
            self.arm_client(True)
            rospy.loginfo("Vehicle armed.")
        except rospy.ServiceException as e:
            rospy.logerr(f"Failed to arm: {e}")

    def takeoff(self):
        try:
            self.takeoff_client(latitude=38.315339, longitude=-76.548108, altitude=40)
            rospy.loginfo("Takeoff command issued.")
        except rospy.ServiceException as e:
            rospy.logerr(f"Failed to take off: {e}")
    

    def load_waypoints(self, filename):
        waypoints = []
        with open(filename, 'r') as file:
            for line in file:
            # Strip any surrounding whitespace from the line
                line = line.strip()
            
            # Skip empty lines
                if not line:
                    continue
            
            # Try to split the line into lat, lon, and alt
                try:
                    lat, lon, alt = line.split(',')
                # Convert to float and append as a tuple
                    waypoints.append((float(lat), float(lon), float(alt)))
                except ValueError:
                # Handle case where the line doesn't contain exactly 3 values
                    print(f"Skipping invalid line: {line}")
                    continue
        return waypoints
    
        
    def run_simulation(self):
        self.clear_waypoints()
        home_coords = (38.315339, -76.548108, 0)
        
        self.set_home(*home_coords)
        self.set_mode("GUIDED")
        self.arm_vehicle()
        self.takeoff()
        rospy.sleep(4)
        #self.file_path = rospy.get_param('waypoint_lap_path')
        self.waypoints=self.load_waypoints("/home/vivek/uav_test/coordinates/lap_waypoints.txt")
        self.push_waypoints(self.waypoints)
        self.set_mode("AUTO")

if __name__ == "__main__":
    try:
        simulation = SimulationLap()
        rospy.spin()
    except rospy.ROSInterruptException as e:
        rospy.logwarn(f"Simulation interrupted: {e}")
