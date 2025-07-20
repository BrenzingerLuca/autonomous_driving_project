import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

# Load the pose log
pose_log_path = "car_logs/pose/pose_log_20250718_194730.csv"
df = pd.read_csv(pose_log_path)

# Extract x and y coordinates
x = df['x'].values
y = df['y'].values

# Compute first and second derivatives using finite differences
dx = np.gradient(x)
dy = np.gradient(y)
ddx = np.gradient(dx)
ddy = np.gradient(dy)

# Compute curvature using the standard formula
kappa = (dx * ddy - dy * ddx) / (dx**2 + dy**2)**1.5

# Replace any NaN or infinite values with zero
kappa = np.nan_to_num(kappa)

# Set the correct wheelbase (in meters)
L = 2.63

# Compute steering angle in radians and convert to degrees
delta_rad = np.arctan(L * kappa)
delta_deg = np.degrees(delta_rad)

# Find maximum absolute steering angle
max_steering_angle = np.max(np.abs(delta_deg))
avg_steering_angle = np.mean(np.abs(delta_deg))
print(delta_deg)

# Print result
print(f"Max steering angle: {max_steering_angle:.2f} degrees")
print(f"Average steering angle: {avg_steering_angle:.2f} degrees")
