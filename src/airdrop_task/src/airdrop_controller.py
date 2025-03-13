#!/usr/bin/env python3
import rospy
from std_msgs.msg import String, Bool
from mavros_msgs.msg import Waypoint, WaypointReached
from mavros_msgs.srv import WaypointPush, WaypointClear, CommandLong, SetMode

class AirdropController:
    def __init__(self):
        rospy.init_node('airdrop_controller_node')
        # rospy.set_param('waypoint_lap_path',"/home/vivek/uav_test/coordinates/lap_waypoints.txt")
        # rospy.set_param('drop_coord_path',"/home/vivek/uav_test/coordinates/airdrop.txt")
        # if rospy.has_param('drop_coord_path'):
        #     self.drop_coord_path = rospy.get_param('drop_coord_path')
        # else:
        #     rospy.logwarn("Parameter 'drop_coord_path' not found on the parameter server.")

        # if rospy.has_param('waypoint_lap_path'):
        #     self.waypoint_lap_path= rospy.get_param('waypoint_lap_path')
        # else:
        #     rospy.logwarn("Parameter 'waypoint_lap_path' not found on the parameter server.")
        
        # Initialize services
        self.waypoint_push_service = rospy.ServiceProxy('mavros/mission/push', WaypointPush)
        self.waypoint_clear_service = rospy.ServiceProxy('mavros/mission/clear', WaypointClear)
        self.command_service = rospy.ServiceProxy('mavros/cmd/command', CommandLong)
        self.set_mode_client = rospy.ServiceProxy("/mavros/set_mode", SetMode)

        #Subscriber and publishers
        rospy.Subscriber("/task_command", String, self.task_command_callback)
        self.task_status_pub = rospy.Publisher("/task_status", Bool, queue_size=1)
        self.waypoint_reached_pub = rospy.Publisher('/waypoint_reached', Bool, queue_size=10)

        
        self.waypoints_reached = 0
        self.total_waypoints = 44
        
        # Wait for services
        rospy.wait_for_service('mavros/mission/push')
        rospy.wait_for_service('mavros/mission/clear')
        rospy.wait_for_service('mavros/cmd/command')
        
        # Store mission sequence for tracking drop points
        self.mission_sequence = []
        self.drop_indices = []  # Store indices of drop waypoints
    
    def set_mode(self, mode):
        try:
            self.set_mode_client(0, mode)
            rospy.loginfo(f"Mode set to {mode}.")
        except rospy.ServiceException as e:
            rospy.logerr(f"Failed to set mode: {e}")

    def waypoint_reached_callback(self, msg):
        rospy.loginfo(f"Waypoint index {msg.wp_seq} reached.")
        self.waypoints_reached += 1
        self.total_waypoints = 44
        
          # Increment the reached waypoint counter
        if self.waypoints_reached==self.total_waypoints and self.cmd== "airdrop":
            self.complete_task()
            

    def complete_task(self):
        """Method to complete the task and publish completion status"""
        try:
            rospy.loginfo("Airdrop completed, task finished.")
            self.task_status_pub.publish(True)
            
        except Exception as e:
            rospy.logwarn("Task is already completed.")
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

    def task_command_callback(self, msg):
        """Handle task command."""
        self.cmd= msg.data
        if self.cmd== "airdrop":
            rospy.loginfo("Airdrop status recieved")
            rospy.Subscriber('/mavros/mission/reached', WaypointReached, self.waypoint_reached_callback)
            self.run_mission()
            #self.task_status_pub.publish(True)
    
    def create_waypoint(self, lat, lon, alt, command=16, hold_time=0):
        """Create a waypoint object."""
        wp = Waypoint()
        wp.frame = 3  # Global frame
        wp.command = command  # MAV_CMD_NAV_WAYPOINT
        wp.is_current = False
        wp.autocontinue = True
        wp.param1 = hold_time  # Hold time in seconds
        wp.param2 = 1.0  # Acceptance radius (1 meters)
        wp.param3 = 0  # Pass through
        wp.param4 = 0  # Yaw
        wp.x_lat = lat
        wp.y_long = lon
        wp.z_alt = alt
        return wp

    def create_drop_waypoint(self, lat,lon,alt=50):
        """Create a waypoint for payload drop location."""
        return self.create_waypoint(lat, lon, alt, hold_time=10)  # 10 second hover

    def create_rtl_waypoint(self):
        """Create Return to Launch waypoint."""
        return self.create_waypoint(0, 0,0, command=20)

    def trigger_payload_delivery(self):
        """Trigger payload delivery mechanism."""
        try:
            self.command_service.call(False, 0, 183, 0, 9, 2000, 0, 0, 0, 0)
            rospy.loginfo("Payload delivery triggered")
            return True
        except rospy.ServiceException as e:
            rospy.logerr(f"Payload delivery failed: {e}")
            return False

    def generate_mission(self):
        """Generate complete mission sequence."""
        # self.waypoint_path = rospy.get_param('waypoint_lap_path')
        # self.drop_path = rospy.get_param('drop_coord_path')
        lap_coords =self.load_waypoints("/home/vivek/uav_test/coordinates/lap_waypoints.txt")
        drop_coords =self.load_waypoints("/home/vivek/uav_test/coordinates/airdrop.txt")
        
        lap_wl = [self.create_waypoint(lat, lon, alt) for lat, lon, alt in lap_coords]
        self.mission_sequence = []
        self.drop_indices = []
        
        for i in range(len(drop_coords)):
            drop_wp = self.create_drop_waypoint(drop_coords[i][0], drop_coords[i][1])
            self.mission_sequence.append(drop_wp)
            self.drop_indices.append(len(self.mission_sequence) - 1)
            self.mission_sequence.extend(lap_wl)
        
        self.mission_sequence.append(self.create_rtl_waypoint())
        return self.mission_sequence

    def upload_mission(self, waypoints):
        """Upload waypoints to the mission."""
        try:
            self.waypoint_clear_service()
            response = self.waypoint_push_service(start_index=0, waypoints=waypoints)
            
            if response.success:
                rospy.loginfo(f"Mission with {len(waypoints)} waypoints successfully uploaded.")
            else:
                rospy.logerr("Error uploading mission.")
                
        except rospy.ServiceException as e:
            rospy.logerr(f"Service call failed: {e}")

    def run_mission(self):
        """Run the entire airdrop mission."""
        rospy.loginfo("Task started.")
        mission_sequence = self.generate_mission()
        self.set_mode("GUIDED")
        self.upload_mission(mission_sequence)
        self.set_mode("AUTO")
        rospy.loginfo("Mission started. Waiting for completion...")
        
        
        


if __name__ == '__main__':
    try:
        controller = AirdropController()
        rospy.spin()
    except rospy.ROSInterruptException as e:
        rospy.logwarn(f"Airdrop interrupted: {e}")

    
