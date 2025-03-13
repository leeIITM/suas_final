#!/usr/bin/env python

import rospy
from std_msgs.msg import String, Bool

class MissionControl:
    def __init__(self):
        rospy.init_node('mission_control', anonymous=True)
        self.task_command_pub = rospy.Publisher('/task_command', String, queue_size=10)
        self.task_status_sub = rospy.Subscriber('/task_status', Bool, self.task_status_callback, queue_size=1)
        self.current_task = None
        self.task_status = False
       
    def start_mission(self):
        rospy.loginfo("Starting mission...")
        rospy.loginfo("Starting simulation_lap tasks...")
        self.execute_tasks("simulation_lap")
        rospy.loginfo("Starting survey tasks...")
        self.execute_tasks("survey")

        rospy.loginfo("Starting airdrop tasks...")
        self.execute_tasks( "airdrop")
        rospy.loginfo("Mission completed!")

    def execute_tasks(self, task_type):
            if rospy.is_shutdown():
                return
            self.start_task(task_type)
            while not rospy.is_shutdown() and not self.task_status:
                rospy.sleep(1.0)
            self.task_status = False

    def start_task(self, task_type):
        rospy.loginfo(f"Starting {task_type}")
        self.current_task = task_type
        task_command = f"{task_type}"
        rospy.sleep(1)
        self.task_command_pub.publish(task_command)

    def task_status_callback(self, msg):
        rospy.loginfo(f"Task Status Update: Completed = {msg.data}")
        if msg.data and self.current_task:
            rospy.loginfo(f"Task {self.current_task} completed")
            self.task_status = True

if __name__ == '__main__':
    try:

        mission_control = MissionControl()
        mission_control.start_mission()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass


