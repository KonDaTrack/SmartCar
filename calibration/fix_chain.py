import numpy as np

def rot_angle(R):
    return np.degrees(np.arccos(np.clip((np.trace(R)-1)/2, -1, 1)))

def euler_zyx(R):
    pitch = np.arcsin(np.clip(-R[2,0], -1, 1))
    roll = np.arctan2(R[2,1], R[2,2])
    yaw = np.arctan2(R[1,0], R[0,0])
    return np.degrees([roll, pitch, yaw])

# Plane result: camera <- lidar (maps lidar points to camera optical).
T_cam_lidar = np.loadtxt('/out/T_lidar_cam.txt')
T_lidar_cam = np.linalg.inv(T_cam_lidar)
T_imu_cam = np.loadtxt('/out/T_imu_cam.txt')

# Correct chain: T_imu_lidar maps lidar -> imu.
T_imu_lidar = T_imu_cam @ T_cam_lidar
T_lidar_imu = np.linalg.inv(T_imu_lidar)
print('T_cam_lidar (camera <- lidar):\n', np.round(T_cam_lidar,9))
print('T_lidar_cam (lidar <- camera):\n', np.round(T_lidar_cam,9))
print('T_imu_lidar:\n', np.round(T_imu_lidar,9))
print('T_lidar_imu:\n', np.round(T_lidar_imu,9))
print('chain T_imu_lidar @ T_lidar_cam - T_imu_cam max:',
      np.max(np.abs(T_imu_lidar @ T_lidar_cam - T_imu_cam)))

old_li = np.eye(4)
old_li[:3,:3] = np.diag([1.0,-1.0,-1.0])
old_li[:3,3] = [-0.96, 0.0, -1.2]
Rrel = T_lidar_imu[:3,:3] @ old_li[:3,:3].T
print('\nvs old GLIM T_lidar_imu:')
print('rotation difference deg:', round(float(rot_angle(Rrel)),3))
print('relative RPY:', np.round(euler_zyx(Rrel),3))
print('translation diff:', np.round(T_lidar_imu[:3,3]-old_li[:3,3],4),
      'norm', round(float(np.linalg.norm(T_lidar_imu[:3,3]-old_li[:3,3])),4))
old_il = np.linalg.inv(old_li)
Rrel2 = T_imu_lidar[:3,:3] @ old_il[:3,:3].T
print('T_imu_lidar diff rot deg:', round(float(rot_angle(Rrel2)),3),
      'RPY', np.round(euler_zyx(Rrel2),3))
print('T_imu_lidar translation diff:', np.round(T_imu_lidar[:3,3]-old_il[:3,3],4),
      'norm', round(float(np.linalg.norm(T_imu_lidar[:3,3]-old_il[:3,3])),4))
# Save corrected files.
np.savetxt('/out/T_lidar_cam_correct.txt', T_lidar_cam, fmt='%.9f')
np.savetxt('/out/T_cam_lidar_correct.txt', T_cam_lidar, fmt='%.9f')
np.savetxt('/out/T_imu_lidar_correct.txt', T_imu_lidar, fmt='%.9f')
np.savetxt('/out/T_lidar_imu_correct.txt', T_lidar_imu, fmt='%.9f')
