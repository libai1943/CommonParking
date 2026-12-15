"""Measure entry into the goal region without changing planning success or cost."""
import numpy as np


def goal_visit(trace, task):
    """Use every closed-loop frame. Columns begin with time, x, y and yaw."""
    dx = trace[:, 1] - task['xf']
    dy = trace[:, 2] - task['yf']
    yaw = trace[:, 3] - task['thetaf']
    deg = np.abs(np.rad2deg(np.arctan2(np.sin(yaw), np.cos(yaw))))
    position = np.maximum(np.abs(dx), np.abs(dy)) <= .05 + 1e-10
    pose = position & (deg <= 1 + 1e-10)
    return dict(entered_position=bool(position.any()), entered_pose=bool(pose.any()),
                final_pose=bool(pose[-1]),
                first_pose_s=float(trace[np.argmax(pose), 0]) if pose.any() else None,
                final_dx_m=float(dx[-1]), final_dy_m=float(dy[-1]),
                final_heading_error_deg=float(deg[-1]))
