#!/usr/bin/env python3

import argparse
import math
import sys
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from fastbot_waypoints.action import WaypointAction


class FastbotTester(Node):

    def __init__(self, goal_x: float, goal_y: float):
        super().__init__(node_name='fastbot_tester')
        
        self.goal_position = Point()
        self.goal_position.x = goal_x
        self.goal_position.y = goal_y
        self.goal_position.z = 0.0
        
        self.current_position = Point()
        self.position_received = False
        
        self.odom_sub = self.create_subscription(
            Odometry, '/fastbot/odom', self.odomCallback, 10
        )
        
        self.action_client = ActionClient(
            self, WaypointAction, 'fastbot_as'
        )

    def info_msg(self, msg: str):
        self.get_logger().info('\033[1;37;44m' + msg + '\033[0m')

    def warn_msg(self, msg: str):
        self.get_logger().warn('\033[1;37;43m' + msg + '\033[0m')

    def error_msg(self, msg: str):
        self.get_logger().error('\033[1;37;41m' + msg + '\033[0m')

    def odomCallback(self, msg):
        self.current_position = msg.pose.pose.position
        self.position_received = True

    def runWaypointAction(self):
        # Sends WaypointAction and waits for completion
        self.info_msg("Waiting for 'fastbot_as' action server")
        while not self.action_client.wait_for_server(timeout_sec=1.0):
            self.info_msg("'fastbot_as' action server not available, waiting...")

        goal_msg = WaypointAction.Goal()
        goal_msg.position = self.goal_position

        self.info_msg(f'Sending goal: ({self.goal_position.x}, {self.goal_position.y})')
        send_goal_future = self.action_client.send_goal_async(goal_msg)

        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()

        if not goal_handle.accepted:
            self.error_msg('Goal rejected')
            return False

        self.info_msg('Goal accepted')
        get_result_future = goal_handle.get_result_async()

        self.info_msg("Waiting for 'WaypointAction' to complete")
        rclpy.spin_until_future_complete(self, get_result_future)
        status = get_result_future.result().status
        
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.error_msg(f'Goal failed with status code: {status}')
            return False

        self.info_msg('Goal succeeded!')
        return True

    def reachesGoal(self, timeout, distance):
        goalReached = False
        start_time = time.time()

        while not goalReached:
            rclpy.spin_once(self, timeout_sec=1)
            
            if not self.position_received:
                continue
                
            if self.distanceFromGoal() < distance:
                goalReached = True
                self.info_msg('*** GOAL REACHED ***')
                return True
            elif timeout is not None:
                if (time.time() - start_time) > timeout:
                    self.error_msg('Robot timed out reaching its goal!')
                    return False

    def distanceFromGoal(self):
        d_x = self.current_position.x - self.goal_position.x
        d_y = self.current_position.y - self.goal_position.y
        distance = math.sqrt(d_x * d_x + d_y * d_y)
        self.info_msg(f'Distance from goal: {distance:.3f}')
        return distance

    def wait_for_odom(self):
        self.info_msg('Waiting for /fastbot/odom...')
        while not self.position_received:
            rclpy.spin_once(self, timeout_sec=1)
        self.info_msg('Odometry received')


def run_test(tester):
    result = True
    
    # Wait for odometry
    tester.wait_for_odom()
    
    # Send goal via action
    if result:
        result = tester.runWaypointAction()
    
    # Verify robot reached goal
    if result:
        tester.info_msg('Waiting 60 seconds for robot to reach goal')
        result = tester.reachesGoal(timeout=60, distance=0.2)
    
    if result:
        tester.info_msg('Test PASSED')
    else:
        tester.error_msg('Test FAILED')
    
    return result


def main(argv=sys.argv[1:]):
    parser = argparse.ArgumentParser(description='Fastbot action server tester')
    parser.add_argument('-x', '--goal_x', type=float, required=True, help='Goal X position')
    parser.add_argument('-y', '--goal_y', type=float, required=True, help='Goal Y position')
    parser.add_argument('-e', '--expect_failure', default='False', help='Expect failure (True/False)')
    
    args, unknown = parser.parse_known_args()
    
    expect_failure = (args.expect_failure == 'True')
    
    rclpy.init()
    
    tester = FastbotTester(goal_x=args.goal_x, goal_y=args.goal_y)
    
    # Wait a bit for everything to start
    time.sleep(3)
    
    passed = run_test(tester)
    
    tester.info_msg('Done testing')
    
    if passed != expect_failure:
        tester.info_msg('Exiting PASSED')
        exit(0)
    else:
        tester.error_msg('Exiting FAILED')
        exit(1)


if __name__ == '__main__':
    main()