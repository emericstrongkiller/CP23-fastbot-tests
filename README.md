**Test Conditions**

**Passing conditions**
- To test with passing conditions, change, in /ros2_ws/src/fastbot_waypoints/src/fastbot_system_test/fastbot_tester.py, 
  the following lines:
20   DIST_TOL = x
21   YAW_TOL = x

To this =>

20   DIST_TOL = 0.2
21   YAW_TOL = 0.15


**Failing conditions**
- To test with failing conditions, change, in /ros2_ws/src/fastbot_waypoints/src/fastbot_system_test/fastbot_tester.py, 
  the following lines:
20   DIST_TOL = x
21   YAW_TOL = x

To this =>

20   DIST_TOL = 0.05
21   YAW_TOL = 0.05