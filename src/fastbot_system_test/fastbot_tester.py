#!/usr/bin/env python3

import math
import sys
import time
import rclpy

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_srvs.srv import Empty
from rclpy.action import ActionClient
from rclpy.node import Node

from fastbot_waypoints.action import WaypointAction

# Parameters
GOAL_X = 1.5
GOAL_Y = 2.0
DIST_TOL = 0.2
YAW_TOL = 0.15

EXPECT_FAILURE = False
POS_TIMEOUT = 2.0


class FastbotTester(Node):
    def __init__(self):
        super().__init__('fastbot_tester')
        self.current_position = Point()
        self.current_yaw = 0.0
        self.position_received = False
        self.odom_sub = self.create_subscription(
            Odometry, '/fastbot/odom', self.odomCallback, 10
        )
        self.action_client = ActionClient(
            self, WaypointAction, 'fastbot_as'
        )

        self.reset_world_client = self.create_client(Empty, '/reset_world')

    def info_msg(self, msg: str):
        self.get_logger().info('\033[1;37;44m' + msg + '\033[0m')

    def warn_msg(self, msg: str):
        self.get_logger().warn('\033[1;37;43m' + msg + '\033[0m')

    def error_msg(self, msg: str):
        self.get_logger().error('\033[1;37;41m' + msg + '\033[0m')

    def odomCallback(self, msg):
        self.current_position = msg.pose.pose.position

        q = msg.pose.pose.orientation
        # yaw from quaternion
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)

        self.position_received = True

    def reset_world(self):
        self.info_msg('Waiting for /reset_world service...')
        while not self.reset_world_client.wait_for_service(timeout_sec=2.0):
            pass
        req = Empty.Request()
        future = self.reset_world_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            self.info_msg('World reset successfull')
            time.sleep(2)
            self.position_received = False
        else:
            self.error_msg('Failed reset world')
            return False

        return True

    def runWaypointAction(self, goal_x, goal_y):
        self.info_msg("Waiting for 'fastbot_as' action server")
        while not self.action_client.wait_for_server(timeout_sec=1.0):
            pass
        goal_msg = WaypointAction.Goal()
        goal_msg.position.x = goal_x
        goal_msg.position.y = goal_y
        goal_msg.position.z = 0.0
        self.info_msg(f'Sending goal: ({goal_x}, {goal_y})')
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

    def reachesGoal(self, goal_x, goal_y, timeout, distance):
        start_time = time.time()
        last_print = 0.0
        while True:
            rclpy.spin_once(self, timeout_sec=1)

            if not self.position_received:
                continue

            d_x = self.current_position.x - goal_x
            d_y = self.current_position.y - goal_y
            dist = math.sqrt(d_x * d_x + d_y * d_y)

            now = time.time()
            if now - last_print > 1.0:
                self.info_msg(f'Distance from goal: {dist:.3f}')
                last_print = now

            if dist < distance:
                self.info_msg('**GOAL REACHED')
                return True

            if timeout is not None and (now - start_time) > timeout:
                self.error_msg('Robot timed out reaching its goal!')
                return False

    def checkFinalYaw(self, expected_yaw, tolerance):
        self.info_msg(
            f'Current yaw: {self.current_yaw:.3f} rad, '
            f'Expected: {expected_yaw:.3f} rad'
        )
        yaw_error = expected_yaw - self.current_yaw
        while yaw_error > math.pi:
            yaw_error -= 2.0 * math.pi
        while yaw_error < -math.pi:
            yaw_error += 2.0 * math.pi
        yaw_error_abs = abs(yaw_error)

        if yaw_error_abs < tolerance:
            self.info_msg(
                f'**YAW CHECK PASSED (error: {yaw_error_abs:.3f} rad)'
            )
            return True
        else:
            self.error_msg(
                f'*YAW CHECK FAILED (error: {yaw_error_abs:.3f} rad)'
            )
            return False

    def wait_for_odom(self):
        self.info_msg('Waiting for /fastbot/odom...')
        while not self.position_received:
            rclpy.spin_once(self, timeout_sec=1)
        self.info_msg('Odometry received')


def run_position_test(tester, goal_x, goal_y):
    tester.info_msg('TEST 1 = Position Check')
    tester.wait_for_odom()

    # always run action
    action_ok = tester.runWaypointAction(goal_x, goal_y)

    pos_ok = False
    if action_ok:
        tester.info_msg(f'Waiting {POS_TIMEOUT} seconds for robot to reach goal')
        pos_ok = tester.reachesGoal(goal_x, goal_y,
                                    timeout=POS_TIMEOUT,
                                    distance=DIST_TOL)

    if action_ok and pos_ok:
        tester.info_msg('Position Test PASSED')
    else:
        tester.error_msg('Position Test FAILED '
                         '(position not within tolerance or timeout)')

    return action_ok and pos_ok


def run_yaw_test(tester, goal_x, goal_y, expected_yaw, yaw_tolerance):
    tester.info_msg('TEST 2: Yaw Check')
    tester.wait_for_odom()

    action_ok = tester.runWaypointAction(goal_x, goal_y)

    pos_ok = False
    yaw_ok = False
    if action_ok:
        tester.info_msg(f'Waiting {POS_TIMEOUT} seconds for robot to reach goal')
        pos_ok = tester.reachesGoal(goal_x, goal_y,
                                    timeout=POS_TIMEOUT,
                                    distance=DIST_TOL)
    if action_ok and pos_ok:
        yaw_ok = tester.checkFinalYaw(expected_yaw, yaw_tolerance)

    if action_ok and pos_ok and yaw_ok:
        tester.info_msg('Yaw Test PASSED')
    else:
        tester.error_msg('Yaw Test FAILED '
                         '(position and/or yaw not within tolerance)')

    return action_ok and pos_ok and yaw_ok


def main(argv=sys.argv[1:]):
    rclpy.init()
    tester = FastbotTester()
    time.sleep(3)

    goal_x = GOAL_X
    goal_y = GOAL_Y

    # always run both tests, even if first fails
    test1_passed = run_position_test(tester, goal_x, goal_y)

    tester.info_msg('World reset..')
    world_ok = tester.reset_world()

    if world_ok:
        expected_yaw = math.atan2(goal_y, goal_x)
        expected_yaw += math.pi / 2.0
        while expected_yaw > math.pi:
            expected_yaw -= 2.0 * math.pi
        while expected_yaw < -math.pi:
            expected_yaw += 2.0 * math.pi

        test2_passed = run_yaw_test(
            tester, goal_x, goal_y, expected_yaw, yaw_tolerance=YAW_TOL
        )
    else:
        tester.error_msg('World reset failed, skipping Yaw Test')
        test2_passed = False

    all_passed = test1_passed and test2_passed
    tester.info_msg('TESTS DONE')
    if all_passed:
        tester.info_msg('TESTS Passed')
    else:
        tester.error_msg('Not all TESTS Passed '
                         '(probably tolerances too strict)')

    if all_passed != EXPECT_FAILURE:
        tester.info_msg('Exiting PASSED')
        exit(0)
    else:
        tester.error_msg('Exiting FAILED')
        exit(1)


if __name__ == '__main__':
    main()