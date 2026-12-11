"""Pure relative-motion validation, geometry, and progress checks."""
import math


def search_rotation_sign(cfg):
    """ROS +Z is counterclockwise when viewed from above the robot."""
    direction = cfg.get("real", {}).get("search_direction", "counterclockwise")
    if direction == "clockwise":
        return -1
    if direction == "counterclockwise":
        return 1
    raise ValueError("invalid search_direction: expected clockwise or counterclockwise")


def rotation_budget(angle, speed, tolerance):
    """Budget for the actual proportional slowdown, plus startup/feedback time."""
    if not all(math.isfinite(x) for x in (angle, speed, tolerance)) or speed<=0 or tolerance<=0:
        raise ValueError('invalid rotation timing parameters')
    angle=abs(angle)
    if angle<=tolerance:
        return 3.0
    floor=min(.08,speed)
    constant=max(0.0,(angle-max(speed,tolerance))/speed)
    proportional=max(0.0,math.log(min(angle,speed)/max(floor,tolerance)))
    final=max(0.0,(min(angle,floor)-tolerance)/floor)
    return min(90.0,math.ceil(2*(constant+proportional+final)+3))


def valid_distance(value):
    return isinstance(value,(int,float)) and not isinstance(value,bool) and .05<=value<=.5 and math.isfinite(value)


def valid_angle(value):
    return isinstance(value,(int,float)) and not isinstance(value,bool) and 5<=abs(value)<=180 and math.isfinite(value)


def forward_progress(start, current):
    if not all(math.isfinite(v) for v in (*start,*current)):
        raise ValueError("non-finite motion feedback")
    dx,dy=current[0]-start[0],current[1]-start[1]
    heading=math.atan2(math.sin(current[2]-start[2]),math.cos(current[2]-start[2]))
    return dx*math.cos(start[2])+dy*math.sin(start[2]), -dx*math.sin(start[2])+dy*math.cos(start[2]), heading


def path_inside(cfg, pose, distance=0.0, angle=0.0):
    from safety.policy import SafetyPolicy
    policy=SafetyPolicy(cfg)
    count=max(1,math.ceil(abs(distance)/.01),math.ceil(abs(angle)/math.radians(2)))
    x,y,yaw=pose
    return all(policy.inside((x+distance*i/count*math.cos(yaw),y+distance*i/count*math.sin(yaw),yaw+angle*i/count))
               for i in range(count+1))
