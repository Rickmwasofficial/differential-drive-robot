from controller import Robot
import math

def run_robot(robot):
    # time of the current world
    timestep = 64
    left_motor = robot.getDevice("motor_1")
    right_motor = robot.getDevice("motor_2")
    left_motor.setPosition(float('inf'))
    left_motor.setVelocity(0.0)
    right_motor.setPosition(float('inf'))
    right_motor.setVelocity(0.0)
    max_speed = 6.28
    
    # create instances for the position sensors(encoders)
    left_ps = robot.getDevice('ps_1')
    right_ps = robot.getDevice('ps_1')
    left_ps.enable(timestep)
    right_ps.enable(timestep)
    
    ps_values = [0,0]
    dist_values = [0,0]
    wheel_radius = 0.025
    dist_btn_wheels = 0.09
    wheel_circum = 2 * 3.14 * wheel_radius
    encoder_unit = wheel_circum / 6.28
    
    robot_pose = [0, 0, 0]
    last_ps_value = [0, 0]
    
    
    # main loop
    while robot.step(timestep) != -1:
        ps_values[0] = left_ps.getValue()
        ps_values[1] = right_ps.getValue()
        
        print("==========================")
        print(f"Position Sensor Values: {ps_values[0]} {ps_values[1]}")
        
        for ind in range(2):
            diff = ps_values[ind] - last_ps_value[ind]
            if diff < 0.001:
                diff = 0
                ps_values[ind] = last_ps_value[ind]
            dist_values[ind] = ps_values[ind] * encoder_unit
            
        print(f"Distance Values: {dist_values[0]} {dist_values[1]}")
        # compute linear and angular velocity
        v = (dist_values[0] + dist_values[1])/2.0
        w = (dist_values[0] + dist_values[1])/dist_btn_wheels
        
        dt = 1
        robot_pose[2] += (w * dt)
        
        vx = v * math.cos(robot_pose[2])
        vy = v * math.sin(robot_pose[2])
        
        robot_pose[0] += (vx * dt)
        robot_pose[1] += (vy * dt)
        
        print(f"Robot pose: {robot_pose}")
        
        left_motor.setVelocity(max_speed)
        right_motor.setVelocity(-max_speed)
        
        for ind in range(2):
            last_ps_value[ind] = ps_values[ind]
        pass

if __name__ == "__main__":
    # Create the robot instance
    my_robot = Robot()
    run_robot(my_robot)
