#!/usr/bin/env python3
import rospy
import math
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point

def potential_field_planner():
    rospy.init_node('potential_field_planner', anonymous=True)
    marker_pub = rospy.Publisher('/visualization_marker', Marker, queue_size=10)
    rospy.sleep(0.5) # Give publisher time to connect

    # Parameters
    K_ATT, K_REP, OBSTACLE_RADIUS = 5.0, 100.0, 5.0
    start_x, start_y = 0.0, 0.0
    goal_x, goal_y = 50.0, 50.0
    obstacles = [(25.0, 25.0), (15.0, 40.0), (40.0, 10.0)]
    step_size = 1.0
    
    # Path calculation
    path_points = []
    current_x, current_y = start_x, start_y
    path_points.append(Point(current_x, current_y, 0))

    for _ in range(500): # Limit iterations
        if math.hypot(current_x - goal_x, current_y - goal_y) <= step_size:
            break

        # Attractive force
        theta_att = math.atan2(goal_y - current_y, goal_x - current_x)
        fx_att = K_ATT * math.cos(theta_att)
        fy_att = K_ATT * math.sin(theta_att)

        # Repulsive force
        fx_rep, fy_rep = 0.0, 0.0
        for ox, oy in obstacles:
            dist = math.hypot(current_x - ox, current_y - oy)
            if dist <= OBSTACLE_RADIUS:
                theta_rep = math.atan2(current_y - oy, current_x - ox)
                mag = K_REP * (1/dist - 1/OBSTACLE_RADIUS) * (1/dist**2)
                fx_rep += mag * math.cos(theta_rep)
                fy_rep += mag * math.sin(theta_rep)
        
        fx, fy = fx_att + fx_rep, fy_att + fy_rep
        move_angle = math.atan2(fy, fx)
        current_x += step_size * math.cos(move_angle)
        current_y += step_size * math.sin(move_angle)
        path_points.append(Point(current_x, current_y, 0))

    # --- Visualization ---
    rate = rospy.Rate(1)
    while not rospy.is_shutdown():
        # Path Marker (LINE_STRIP)
        path_marker = Marker(header=Marker().header, ns="path", id=0, type=Marker.LINE_STRIP, action=Marker.ADD,
            points=path_points, scale=Point(0.3,0,0), color=Marker().color)
        path_marker.header.frame_id = "map"
        path_marker.color.a, path_marker.color.g = 1.0, 1.0

        # Obstacles Marker (SPHERE_LIST)
        obs_marker = Marker(header=Marker().header, ns="obstacles", id=1, type=Marker.SPHERE_LIST, action=Marker.ADD,
            scale=Point(OBSTACLE_RADIUS*2, OBSTACLE_RADIUS*2, 0.1), color=Marker().color)
        obs_marker.header.frame_id = "map"
        obs_marker.color.a, obs_marker.color.r = 0.7, 1.0
        for ox, oy in obstacles:
            obs_marker.points.append(Point(ox, oy, 0))

        # Start/Goal Marker (CUBE_LIST)
        sg_marker = Marker(header=Marker().header, ns="start_goal", id=2, type=Marker.CUBE_LIST, action=Marker.ADD,
            points=[Point(start_x, start_y, 0), Point(goal_x, goal_y, 0)],
            scale=Point(2,2,2), colors=[Marker().color, Marker().color])
        sg_marker.header.frame_id = "map"
        sg_marker.colors[0].a, sg_marker.colors[0].b = 1.0, 1.0 # Start = Blue
        sg_marker.colors[1].a, sg_marker.colors[1].g = 1.0, 1.0 # Goal = Green
        
        marker_pub.publish(path_marker)
        marker_pub.publish(obs_marker)
        marker_pub.publish(sg_marker)
        rate.sleep()

if __name__ == '__main__':
    try:
        potential_field_planner()
    except rospy.ROSInterruptException:
        pass
