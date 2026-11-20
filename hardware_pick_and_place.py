import time
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from so101_control import move_to_joints, current_joints
from so101_forward_kinematics import get_forward_kinematics

# settings
PORT = "/dev/tty.usbmodem5B140302771"
ROBOT_ID = "Pooja"                     

# configurations
# Same dictionaries as mojoco_forward_kinematics_PnP.py (degrees, gripper 0-100)
starting_configuration = {
    'shoulder_pan': -45.0, 'shoulder_lift': 45.0, 'elbow_flex': -45.0,
    'wrist_flex': 90.0, 'wrist_roll': 0.0, 'gripper': 50
}
starting_configuration_closed = {
    'shoulder_pan': -45.0, 'shoulder_lift': 45.0, 'elbow_flex': -45.0,
    'wrist_flex': 90.0, 'wrist_roll': 0.0, 'gripper': 5
}
lift_configuration = {
    'shoulder_pan': -45.0, 'shoulder_lift': 20.0, 'elbow_flex': -45.0,
    'wrist_flex': 90.0, 'wrist_roll': 0.0, 'gripper': 5
}
carry_configuration = {
    'shoulder_pan': 45.0, 'shoulder_lift': 20.0, 'elbow_flex': -45.0,
    'wrist_flex': 90.0, 'wrist_roll': 0.0, 'gripper': 5
}
final_configuration_closed = {
    'shoulder_pan': 45.0, 'shoulder_lift': 45.0, 'elbow_flex': -45.0,
    'wrist_flex': 90.0, 'wrist_roll': 0.0, 'gripper': 5
}
final_configuration = {
    'shoulder_pan': 45.0, 'shoulder_lift': 45.0, 'elbow_flex': -45.0,
    'wrist_flex': 90.0, 'wrist_roll': 0.0, 'gripper': 50
}


def to_pos_keys(config):
    # so101-control names joints 'shoulder_pan.pos' instead of 'shoulder_pan'
    return {f"{joint}.pos": value for joint, value in config.items()}


# object locations
pick_position, _ = get_forward_kinematics(starting_configuration)
place_position, _ = get_forward_kinematics(final_configuration)
print("Place the object at (x, y, z) in metres, measured from the robot base:")
print("  pick :", pick_position.round(3))
print("  place:", place_position.round(3))

#Connect to the Robot
robot = SO101Follower(SO101FollowerConfig(
    port=PORT,
    id=ROBOT_ID,
    use_degrees=True,           # joints in degrees, same as the simulation
    max_relative_target=10.0,
))
robot.connect(calibrate=False)  # use the existing calibration file


def move(config, duration):
    # Reads the robot's real current position, then interpolates to config
    move_to_joints(robot, config, duration_s=duration)


def hold(duration):
    # The motors keep their last goal position, so holding is just waiting
    time.sleep(duration)


try:
    # Robot's Current Position
    starting_pose = current_joints(robot)

    # All the sequences of operation
    move(to_pos_keys(starting_configuration), 2.0)          # 1  above the object, open
    hold(1.0)
    move(to_pos_keys(starting_configuration_closed), 1.0)   # 2  grab
    hold(0.5)
    move(to_pos_keys(lift_configuration), 2.0)              # 3  lift
    move(to_pos_keys(carry_configuration), 2.0)             # 4  swing to place side
    move(to_pos_keys(final_configuration_closed), 2.0)      # 5  lower
    hold(0.5)
    move(to_pos_keys(final_configuration), 1.0)             # 6  release
    hold(1.0)

    # return to the starting pose
    move(starting_pose, 2.0)

finally:
    # disconnects the robot
    robot.disconnect()