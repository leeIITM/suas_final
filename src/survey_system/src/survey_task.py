#!/usr/bin/env python3
import rospy
import time
from std_msgs.msg import String, Bool
from sensor_msgs.msg import Image, NavSatFix
from mavros_msgs.msg import Waypoint, WaypointReached
from mavros_msgs.srv import WaypointPush, WaypointClear, SetMode
from cv_bridge import CvBridge
import cv2
from PIL import Image as PILImage
import piexif
import math
from geopy.distance import geodesic

SAVE_DIR = "/home/vivek/syncthing"

class SurveyAndImageCapture:
    def __init__(self):
        rospy.init_node('survey_and_geotagging_node', anonymous=True)
        # rospy.set_param('boundary_path',"/home/vivek/uav_test/coordinates/survey_boundary.txt")
        # if rospy.has_param('boundary_path'):
        #     self.boundary_path = rospy.get_param('boundary_path')
        # else:
        #     rospy.logwarn("Parameter 'boundary_path' not found on the parameter server.")
        
        #Service_client
        self.set_mode_client = rospy.ServiceProxy("/mavros/set_mode", SetMode)

        # Initialize class variables
        self.frame_counter = 0
        self.latest_latitude = None
        self.latest_longitude = None
        self.latest_altitude = None
        self.waypoints_reached = 0
        self.total_waypoints = 59
        
        # Initialize camera
        '''self.cap = cv2.VideoCapture(0)
        if not self.cap.isOpened():
            raise Exception("Failed to open camera")'''
            
        # Publishers
        
        self.task_command_pub = rospy.Publisher('/task_status', Bool, queue_size=10)
        self.global_pub = rospy.Publisher('global', String, queue_size=10)
        self.waypoint_reached_pub = rospy.Publisher('/waypoint_reached', Bool, queue_size=10)
        
        
        # Subscribers
        rospy.Subscriber('/task_command', String, self.task_command_callback)
        rospy.Subscriber("/mavros/global_position/raw/fix", NavSatFix, self.gps_callback)

    def start_survey(self, boundary_coordinates, spacing=28.5, altitude=75):
        """Initialize and start the survey mission"""
        waypoint_list = self.generate_zigzag_waypoints(boundary_coordinates, altitude, spacing)
        self.set_mode("GUIDED")
        self.create_waypoint(waypoint_list)
        rospy.loginfo("Survey and geotagging node is running.")
        self.set_mode("AUTO")
        
    def load_boundary(self, filename):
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
                    lat, lon= line.split(',')
                # Convert to float and append as a tuple
                    waypoints.append([float(lat), float(lon)])
                except ValueError:
                # Handle case where the line doesn't contain exactly 3 values
                    print(f"Skipping invalid line: {line}")
                    continue
    
        return waypoints


    def set_mode(self, mode):
        try:
            self.set_mode_client(0, mode)
            rospy.loginfo(f"Mode set to {mode}.")
        except rospy.ServiceException as e:
            rospy.logerr(f"Failed to set mode: {e}")
    
    def task_command_callback(self, msg):
        try:
            self.cmd= msg.data
            if self.cmd == "survey":
                rospy.loginfo("Survey status recieved")
                rospy.Subscriber('/mavros/mission/reached', WaypointReached, self.waypoint_reached_callback)

                # Start survey when the command is 'survey'
                #self.boundary_coordinates= rospy.get_param('boundary_path')
                self.boundary_coordinates=self.load_boundary("/home/vivek/uav_test/coordinates/survey_boundary.txt")
                self.start_survey(self.boundary_coordinates)
            else:
                pass
        except Exception as e:
            rospy.logerr(f"Error in task_command_callback: {str(e)}")
    
    def complete_task(self):
        """Method to complete the task and publish completion status"""
        try:
            rospy.loginfo("Survey completed, task finished.")
            self.task_command_pub.publish(True)
            # while not rospy.is_shutdown():
            #     time.sleep(1)
        except Exception as e:
            rospy.logwarn("Task is already completed.")

    def frame_callback(self, msg):
        try:
            self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            rospy.logerr(f"Failed to convert ROS Image to OpenCV image: {e}")

    def gps_callback(self, msg):
        self.latest_latitude = msg.latitude
        self.latest_longitude = msg.longitude
        self.latest_altitude = msg.altitude

    def waypoint_reached_callback(self, msg):
        rospy.loginfo(f"Waypoint index {msg.wp_seq} reached.")
        self.waypoints_reached += 1 
        self.total_waypoints = 59
        
         # Increment the reached waypoint counter
        if self.waypoints_reached==self.total_waypoints and self.cmd == "survey":
            self.complete_task()
    
    


    def capture_and_save_image(self):
        if self.latest_frame is not None:
            file_path = f"{SAVE_DIR}/frame_{self.frame_counter}.jpg"
            cv2.imwrite(file_path, frame)
            rospy.loginfo(f"Captured and saved image: {file_path}")

            if all(x is not None for x in [self.latest_latitude, self.latest_longitude, self.latest_altitude]):
                try:
                    self.add_geotag_metadata(file_path)
                except Exception as e:
                    rospy.logerr(f"Geotagging failed: {str(e)}")
            else:
                rospy.logwarn("GPS data unavailable; skipping geotagging.")
            
            self.frame_counter += 1

    def add_geotag_metadata(self, image_path):
        def decimal_to_dms(decimal_degrees):
            """Convert decimal degrees to degrees, minutes, seconds"""
            degrees = int(abs(decimal_degrees))
            minutes_full = abs(decimal_degrees - degrees) * 60
            minutes = int(minutes_full)
            seconds = (minutes_full - minutes) * 60
            return [(degrees, 1), (minutes, 1), (int(seconds * 10), 10)]

        try:
            gps_ifd = {
                piexif.GPSIFD.GPSLatitudeRef: 'N' if self.latest_latitude >= 0 else 'S',
                piexif.GPSIFD.GPSLatitude: decimal_to_dms(abs(self.latest_latitude)),
                piexif.GPSIFD.GPSLongitudeRef: 'E' if self.latest_longitude >= 0 else 'W',
                piexif.GPSIFD.GPSLongitude: decimal_to_dms(abs(self.latest_longitude)),
                piexif.GPSIFD.GPSAltitudeRef: 1 if self.latest_altitude < 0 else 0,
                piexif.GPSIFD.GPSAltitude: (int(abs(self.latest_altitude * 10)), 10)
            }
            
            exif_dict = {"GPS": gps_ifd}
            exif_bytes = piexif.dump(exif_dict)
            
            with PILImage.open(image_path) as img:
                piexif.insert(exif_bytes, image_path)
            rospy.loginfo(f"Geotag metadata added to {image_path}")
            
        except Exception as e:
            raise Exception(f"Metadata addition failed: {str(e)}")

    def calculate_initial_bearing(self, point1, point2):
        lat1, lon1 = math.radians(point1[0]), math.radians(point1[1])
        lat2, lon2 = math.radians(point2[0]), math.radians(point2[1])
        
        d_lon = lon2 - lon1
        x = math.sin(d_lon) * math.cos(lat2)
        y = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(d_lon)
        initial_bearing = math.atan2(x, y)
        
        return (math.degrees(initial_bearing) + 360) % 360

    def generate_zigzag_waypoints(self, boundary, altitude, spacing, seq_start=2):
        def is_inside_rectangle(point, rect):
            def cross_product(p1, p2, p3):
                return (p2[0] - p1[0]) * (p3[1] - p1[1]) - (p2[1] - p1[1]) * (p3[0] - p1[0])
            return all(cross_product(rect[i], rect[(i + 1) % 4], point) >= 0 for i in range(4))

        long_side_bearing = self.calculate_initial_bearing(boundary[0], boundary[1])
        short_side_bearing = (long_side_bearing + 90) % 360

        waypoints = []
        current_row_start = boundary[0]
        direction = 1

        while True:
            current_row = []
            current_point = current_row_start

            while is_inside_rectangle(current_point, boundary):
                current_row.append((current_point[0], current_point[1], altitude))
                step = geodesic(meters=spacing).destination(current_point, long_side_bearing)
                current_point = (step.latitude, step.longitude)

            if direction == 1:
                waypoints.extend(current_row)
            else:
                waypoints.extend(reversed(current_row))
            direction *= -1

            step = geodesic(meters=spacing).destination(current_row_start, short_side_bearing)
            current_row_start = (step.latitude, step.longitude)
            
            if not is_inside_rectangle(current_row_start, boundary):
                break

        return waypoints

    def create_waypoint(self, waypoint_list):
        self.waypoint_clear_client()
        waypoints = []

        for lat, long, alt in waypoint_list:
            wp = Waypoint()
            wp.frame = 3
            wp.command = 16
            wp.is_current = False
            wp.autocontinue = True
            wp.param1 = wp.param2 = wp.param3 = wp.param4 = 0
            wp.x_lat = lat
            wp.y_long = long
            wp.z_alt = alt
            waypoints.append(wp)

        try:
            service = rospy.ServiceProxy('mavros/mission/push', WaypointPush, persistent=True)
            response = service.call(start_index=0, waypoints=waypoints)
            rospy.loginfo("Mission successfully written." if response.success else "Error writing mission.")
        except rospy.ServiceException as e:
            rospy.logerr(f"Service call failed: {e}")

    def waypoint_clear_client(self):
        try:
            response = rospy.ServiceProxy('mavros/mission/clear', WaypointClear)
            return response.call().success
        except rospy.ServiceException as e:
            rospy.logerr(f"Service call failed: {e}")
            return False

if __name__ == "__main__":
    try:
        survey = SurveyAndImageCapture()
        rospy.spin()

    except rospy.ROSInterruptException:
        pass
