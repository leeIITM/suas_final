#!/usr/bin/env python3

import rospy

def read_file(file_path):
    """Reads and prints the content of the file."""
    try:
        with open(file_path, 'r') as file:
            content = file.read()
            rospy.loginfo("File content: \n%s", content)
    except FileNotFoundError:
        rospy.logerr("File not found at the specified path: %s", file_path)

def wait_for_param():
    """Waits for the 'file_path' parameter to be set."""
    while not rospy.is_shutdown():
        if rospy.has_param('file_path'):
            file_path = rospy.get_param('file_path')
            rospy.loginfo("File path parameter found: %s", file_path)
            read_file(file_path)
            break
        else:
            rospy.logwarn("file_path parameter not set yet. Waiting...")
            rospy.sleep(1)  # Wait for 1 second before checking again

if __name__ == '__main__':
    rospy.init_node('file_reader_node')

    # Wait for the 'file_path' parameter to be set before proceeding
    wait_for_param()
