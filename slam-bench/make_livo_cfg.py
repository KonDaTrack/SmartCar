#!/usr/bin/env python3
"""FAST-LIVO2 configs for the SmartCar C16 + VX1000 + D435i colour stream.

extrinsic_T/R = T_imu_lidar (LiDAR -> IMU, imu_link NED)
Rcl / Pcl     = T_cam_lidar  (camera <- LiDAR), colour optical frame
img_time_offset: t_imu = t_cam + td_cam_imu (0.040 s from VINS)
"""
import os
from pathlib import Path

OUT = Path('/results/livo_cfg')
OUT.mkdir(parents=True, exist_ok=True)

# Factory intrinsics from the bag's /camera/camera/color/camera_info.
CAM = {
    'cam_model': 'Pinhole',
    'cam_width': 640,
    'cam_height': 480,
    'scale': 1.0,
    'cam_fx': 613.1266,
    'cam_fy': 611.9500,
    'cam_cx': 324.3585,
    'cam_cy': 237.4058,
    'cam_d0': 0.0,
    'cam_d1': 0.0,
    'cam_d2': 0.0,
    'cam_d3': 0.0,
}

VARIANTS = {
    'static': {
        'extrinsic_T': [1.2, 0.0, -1.27],
        'extrinsic_R': [0.0, 1.0, 0.0,
                        1.0, 0.0, 0.0,
                        0.0, 0.0, -1.0],
        'Rcl': [0.999275825, -0.032814866, -0.019261639,
                -0.021236270, -0.060929432, -0.997916142,
                0.031572883, 0.997602520, -0.061582174],
        'Pcl': [0.064926228, -0.195046184, -0.445512710],
    },
    'calib': {
        'extrinsic_T': [1.153771677, 0.049744817, -1.263433384],
        'extrinsic_R': [0.029703175, 0.997433796, -0.065142487,
                        0.999393990, -0.030818437, -0.016182613,
                        -0.018148675, -0.064622335, -0.997744747],
        'Rcl': [0.999275825, -0.032814866, -0.019261639,
                -0.021236270, -0.060929432, -0.997916142,
                0.031572883, 0.997602520, -0.061582174],
        'Pcl': [0.064926228, -0.195046184, -0.445512710],
    },
}

# Camera-LiDAR calibration is the same for both variants; only the LiDAR-IMU
# extrinsic differs between static TF and the calibration chain.

MAIN = """common:
  img_topic: "/camera/camera/color/image_raw"
  lid_topic: "/lslidar_point_cloud"
  imu_topic: "/imu/data"
  img_en: {img_en}
  lidar_en: 1
  ros_driver_bug_fix: false

extrin_calib:
  extrinsic_T: [{ext_T}]
  extrinsic_R: [{ext_R}]
  Rcl: [{Rcl}]
  Pcl: [{Pcl}]

time_offset:
  imu_time_offset: 0.0
  img_time_offset: 0.040
  exposure_time_init: 0.0

preprocess:
  point_filter_num: 3
  filter_size_surf: 0.5
  lidar_type: 2        # VELO16 (Velodyne layout)
  scan_line: 16
  blind: 0.5

vio:
  max_iterations: 5
  outlier_threshold: 1000
  img_point_cov: 1000
  patch_size: 8
  patch_pyrimid_level: 4
  normal_en: true
  raycast_en: false
  inverse_composition_en: false
  exposure_estimate_en: true
  inv_expo_cov: 0.1

imu:
  imu_en: true
  imu_int_frame: 30
  acc_cov: 2.0
  gyr_cov: 0.1
  b_acc_cov: 0.0001
  b_gyr_cov: 0.0001

lio:
  max_iterations: 5
  dept_err: 0.02
  beam_err: 0.05
  min_eigen_value: 0.005
  voxel_size: 2.0
  max_layer: 2
  max_points_num: 50
  layer_init_num: [5, 5, 5, 5, 5]

local_map:
  map_sliding_en: false
  half_map_size: 100
  sliding_thresh: 8

uav:
  imu_rate_odom: false
  gravity_align_en: false

publish:
  dense_map_en: false
  pub_effect_point_en: false
  pub_plane_en: false
  pub_scan_num: 1
  blind_rgb_points: 0.0

evo:
  seq_name: "smartcar"
  pose_output_en: true

pcd_save:
  pcd_save_en: false
  type: 0
  colmap_output_en: false
  filter_size_pcd: 0.15
  interval: -1

image_save:
  img_save_en: false
  interval: 1
"""


def fmt(v):
    return ', '.join('%.9f' % x for x in v)


for name, v in VARIANTS.items():
    for img_en in (1, 0):
        tag = 'livo' if img_en else 'lio'
        text = MAIN.format(
            img_en=img_en,
            ext_T=fmt(v['extrinsic_T']),
            ext_R=fmt(v['extrinsic_R']),
            Rcl=fmt(v['Rcl']),
            Pcl=fmt(v['Pcl']))
        p = OUT / ('fastlivo2_%s_%s.yaml' % (name, tag))
        p.write_text(text)
        print('wrote', p)

cam = OUT / 'camera_pinhole.yaml'
cam.write_text('\n'.join('%s: %s' % (k, v) for k, v in CAM.items()) + '\n')
print('wrote', cam)
