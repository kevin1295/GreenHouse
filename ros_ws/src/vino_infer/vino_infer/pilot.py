import os
import json
import numpy as np
import array
import pathlib

import datetime
import PIL
from std_msgs.msg import Bool, Float32
from sensor_msgs.msg import Image, Imu, NavSatFix, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from carla_msgs.msg import CarlaEgoVehicleControl, CarlaRoute, CarlaSpeedometer
import carla
from cv_bridge.core import CvBridge
import transforms3d

from collections import deque
import time

from .planner import RoutePlanner

POINTS_SCALE = 16384
SAVE_PATH = os.environ.get('SAVE_PATH', None)

def align_points(points, num_points=POINTS_SCALE):
    """
    将点云对齐到固定点数 num_points，并保持点的原始顺序。

    参数:
        points: numpy.ndarray, shape (N, C) 或 (N,) 原始点云
        num_points: int, 目标点数

    返回:
        aligned: numpy.ndarray, shape (num_points, C) 或 (num_points,)
    """
    N = points.shape[0]
    C = points.shape[1] if points.ndim == 2 else 1

    # 初始化输出数组和掩码
    if points.ndim == 1:
        aligned = np.zeros(num_points, dtype=points.dtype)
    else:
        aligned = np.zeros((num_points, C), dtype=points.dtype)

    if N >= num_points:
        # 随机选择 num_points 个不重复的索引
        indices = np.random.choice(N, num_points, replace=False)
        # 按索引升序排序，以保持原始顺序
        indices.sort()
        # 取对应点
        aligned[:] = points[indices]
    else:
    	# 点数不足：复制所有点，剩余部分补零
        aligned[:N] = points
    return aligned

def _image_transform(data:Image) -> np.ndarray:
    """
    图像数据预处理

    参数:
        data: array.array, shape (H, W, C) 原始图像数据，通道顺序为 BGRA

    返回:
        data: numpy.ndarray, shape (H, W, C) 预处理后的图像数据，通道顺序为 RGB
    """
    bridge = CvBridge()
    img = bridge.imgmsg_to_cv2(data, "rgb8")
    img = img.astype(np.float32) / 255.0
    
    mean = np.array([0.485, 0.456, 0.406])
    std = np.array([0.229, 0.224, 0.225])
    img = (img - mean) / std
    return np.array(img)

def _speed_transform(data:CarlaSpeedometer) -> np.ndarray:
    return np.array([data.speed / 12.0])

def _gps_transform(data:NavSatFix) -> np.ndarray:
    """
    GPS数据预处理

    参数:
        data: NavSatFix, 原始GPS数据

    返回:
        data: numpy.ndarray, shape (2,) 预处理后的GPS数据，包含经度和纬度
    """
    data = np.array([data.latitude, data.longitude])
    return data

def _lidar_transform(data:PointCloud2) -> np.ndarray:
    """
    LIDAR数据预处理

    参数:
        data: PointCloud2, 原始LIDAR数据

    返回:
        data: numpy.ndarray, shape (16384, 4), dtype=float32 预处理后的LIDAR数据，包含点云坐标
    """
    data = read_points_numpy(data)
    data = align_points(data)
    return data

def _imu_transform(data:Imu) -> float:
    """
    IMU数据预处理

    参数:
        data: Imu, 原始IMU数据

    返回:
        data: float, 预处理后的IMU数据，包含航向角
    """
    q_x = data.orientation.x
    q_y = data.orientation.y
    q_z = data.orientation.z
    q_w = data.orientation.w

    roll, pitch, yaw = transforms3d.euler.quat2euler([q_x, q_y, q_z, q_w])
    # 坐标系适配：ROS 与 UE/Carla 的差异修正
    # - ROS 坐标系：ENU（东-北-上），yaw=0 朝东，yaw=π/2 朝北，逆时针为正
    # - UE/Carla 坐标系：yaw=0 朝北（(0,-1,0)），顺时针为正
    # 修正逻辑：ROS yaw 转换为 Carla compass = - (yaw - π/2)
    carla_compass = - (yaw - np.pi / 2)

    # 归一化到 [0, 2π) 范围（可选，保证数值在合理区间）
    # [Carla IMU Sensor](https://carla.readthedocs.io/en/latest/ref_sensors/#imu-sensor)
    carla_compass = carla_compass % (2 * np.pi)
    return carla_compass

def _route_transform(data:CarlaRoute):
    cmd_seq = data.road_options
    pose_seq = data.poses
    plan = []
    assert len(cmd_seq) == len(pose_seq), "Command sequence and pose sequence must have the same length"
    for cmd, pose in zip(cmd_seq, pose_seq):
        plan.append(
            (
                {
                    'lat': pose.position.y,
                    'lon': pose.position.x,
                    'alt': pose.position.z,
                },
                cmd
            )
        )
    return plan

class PilotConfig:
	""" base architecture configurations """
	# Data
	seq_len = 1 # input timesteps
	pred_len = 4 # future waypoints predicted

	ignore_sides = True # don't consider side cameras
	ignore_rear = True # don't consider rear cameras

	input_resolution = 256

	scale = 1 # image pre-processing
	crop = 256 # image pre-processing

	# Controller
	turn_KP = 0.90
	turn_KI = 0.70
	turn_KD = 0.3
	turn_n = 40 # buffer size

	speed_KP = 5.0
	speed_KI = 0.5
	speed_KD = 1.0
	speed_n = 40 # buffer size

	max_throttle = 0.75 # upper limit on throttle signal value in dataset
	brake_speed = 0.4 # desired speed below which brake is triggered
	brake_ratio = 1.1 # ratio of speed to desired speed at which brake is triggered
	clip_delta = 0.25 # maximum change in speed input to logitudinal controller

	aim_dist = 4.0 # distance to search around for aim point
	angle_thresh = 0.3 # outlier control detection angle
	dist_thresh = 10 # target point y-distance for outlier filtering

	speed_weight = 0.05
	value_weight = 0.001
	features_weight = 0.05

	def __init__(self, **kwargs):
		for k,v in kwargs.items():
			setattr(self, k, v)

class PIDController(object):
    def __init__(self, K_P=1.0, K_I=0.0, K_D=0.0, n=20):
        self._K_P = K_P
        self._K_I = K_I
        self._K_D = K_D

        self._window = deque([0 for _ in range(n)], maxlen=n)
        self._max = 0.0
        self._min = 0.0

    def step(self, error):
        self._window.append(error)
        self._max = max(self._max, abs(error))
        self._min = -abs(self._max)

        if len(self._window) >= 2:
            integral = np.mean(self._window)
            derivative = (self._window[-1] - self._window[-2])
        else:
            integral = 0.0
            derivative = 0.0

        return self._K_P * error + self._K_I * integral + self._K_D * derivative

class Pilot:
    def __init__(self, log_port, config=None):
        config = config if config is not None else PilotConfig()
        self.config = config
        self.turn_controller = PIDController(K_P=config.turn_KP, K_I=config.turn_KI, K_D=config.turn_KD, n=config.turn_n)
        self.speed_controller = PIDController(K_P=config.speed_KP, K_I=config.speed_KI, K_D=config.speed_KD, n=config.speed_n)
        
        if SAVE_PATH is not None:
            now = datetime.datetime.now()
            string = pathlib.Path(os.environ['ROUTES']).stem + '_'
            string += '_'.join(map(lambda x: '%02d' % x, (now.month, now.day, now.hour, now.minute, now.second)))

            print (string)

            self.save_path = pathlib.Path(os.environ['SAVE_PATH']) / string
            self.save_path.mkdir(parents=True, exist_ok=False)
            (self.save_path / 'rgb').mkdir()
            (self.save_path / 'meta').mkdir()

        self.alpha = 0.3
        self.status = 0
        self.steer_step = 0
        self.last_moving_status = 0
        self.last_moving_step = -1
        self.last_steers = deque()

        self.step = -1
        self.wall_start = time.time()
        self.initialized = False

        self.log = log_port

    def set_global_plan(self, global_plan:CarlaRoute):
        self._route_planner = RoutePlanner(4.0, 50.0)
        self._route_planner.set_route(_route_transform(global_plan), True)
        self.initialized = True
    
    def preprocess(self, rgb, speed, gps, lidar, imu):
        rgb = _image_transform(rgb) # (H, W, C)
        speed = _speed_transform(speed)
        gps = _gps_transform(gps)
        lidar = _lidar_transform(lidar)
        compass = _imu_transform(imu)

        self.log.info(f'lidar shape: {lidar.shape}')
        self.log.info(f'lidar value type: {lidar.dtype}')

        self.step += 1

        if np.isnan(compass):
            compass = 0.0
        pos = (gps - self._route_planner.mean) * self._route_planner.scale
        next_wp, next_cmd = self._route_planner.run_step(pos)
        
        theta = compass + np.pi/2
        R = np.array([
            [np.cos(theta), -np.sin(theta)],
            [np.sin(theta), np.cos(theta)]
        ])

        local_command_point = np.array([next_wp[0]-pos[0], next_wp[1]-pos[1]])
        local_command_point = R.T.dot(local_command_point)

        """ oh my god, whose code is this?
        (https://github.com/OpenDriveLab/TCP/blob/main/leaderboard/team_code/tcp_agent.py#L166)
        result['target_point'] = tuple(local_command_point) 
        (https://github.com/OpenDriveLab/TCP/blob/main/leaderboard/team_code/tcp_agent.py#L197)
        tick_data['target_point'] = [torch.FloatTensor([tick_data['target_point'][0]]),
                                    torch.FloatTensor([tick_data['target_point'][1]])]
        target_point = torch.stack(tick_data['target_point'], dim=1).to('cuda', dtype=torch.float32)
        """

        target_point = local_command_point.reshape(1, 2)

        cmd_one_hot = [0] * 6
        cmd_one_hot[4 if next_cmd<0 else next_cmd] = 1
        self.log.info(f'cmd_next: {next_cmd}')
        
        rgb = np.expand_dims(rgb.transpose((2, 0, 1)), axis=0) # shape (H, W, C) -> (B, C, H, W) [1, 3, 256, 900]

        state = np.concatenate([speed, target_point.squeeze(), cmd_one_hot], axis=0).reshape(1, -1) # [1, 1+2+6=9]
        target_point = target_point.reshape(1, 2) # [1, 2]
        lidar = np.expand_dims(lidar, axis=0) # [1, 16384, 4]
        
        metadata = {'next_cmd': next_cmd, 'speed': speed, 'next_wp': next_wp}
        self.tick_data = {
            'rgb': rgb.copy().transpose((0, 2, 3, 1)).squeeze(0), # (B, C, H, W) -> (H, W, C)
        }
        return rgb, state, target_point, lidar, metadata

    def _get_action_beta(self, alpha, beta):
        x = np.zeros_like(alpha)
        x[:, 1] += 0.5
        mask1 = (alpha > 1) & (beta > 1)
        x[mask1] = (alpha[mask1]-1)/(alpha[mask1]+beta[mask1]-2)

        mask2 = (alpha <= 1) & (beta > 1)
        x[mask2] = 0.0

        mask3 = (alpha > 1) & (beta <= 1)
        x[mask3] = 1.0

        # mean
        mask4 = (alpha <= 1) & (beta <= 1)
        x[mask4] = alpha[mask4]/np.clip((alpha[mask4]+beta[mask4]), min=1e-5)

        x = x * 2 - 1

        return x

    def postprocess(self, pred, nxt_cmd, gt_velocity, target_point):

        steer_ctrl, throttle_ctrl, brake_ctrl, metadata = self.process_action(pred, nxt_cmd, gt_velocity, target_point)

        steer_traj, throttle_traj, brake_traj, metadata_traj = self.control_pid(pred['pred_wp'], gt_velocity, target_point)
        if brake_traj < 0.05: brake_traj = 0.0
        if throttle_traj > brake_traj: brake_traj = 0.0

        self.pid_metadata = metadata_traj
        control = {}

        if self.status == 0:
            self.alpha = 0.3
            self.pid_metadata['agent'] = 'traj'
            control['steer'] = np.clip(self.alpha*steer_ctrl + (1-self.alpha)*steer_traj, -1, 1)
            control['throttle'] = np.clip(self.alpha*throttle_ctrl + (1-self.alpha)*throttle_traj, 0, 0.75)
            control['brake'] = np.clip(self.alpha*brake_ctrl + (1-self.alpha)*brake_traj, 0, 1)
        else:
            self.alpha = 0.3
            self.pid_metadata['agent'] = 'ctrl'
            control['steer'] = np.clip(self.alpha*steer_traj + (1-self.alpha)*steer_ctrl, -1, 1)
            control['throttle'] = np.clip(self.alpha*throttle_traj + (1-self.alpha)*throttle_ctrl, 0, 0.75)
            control['brake'] = np.clip(self.alpha*brake_traj + (1-self.alpha)*brake_ctrl, 0, 1)

        self.pid_metadata['steer_ctrl'] = float(steer_ctrl)
        self.pid_metadata['steer_traj'] = float(steer_traj)
        self.pid_metadata['throttle_ctrl'] = float(throttle_ctrl)
        self.pid_metadata['throttle_traj'] = float(throttle_traj)
        self.pid_metadata['brake_ctrl'] = float(brake_ctrl)
        self.pid_metadata['brake_traj'] = float(brake_traj)

        if control['brake'] > 0.5:
            control['throttle'] = float(0)

        if len(self.last_steers) >= 20:
            self.last_steers.popleft()
        self.last_steers.append(abs(float(control['steer'])))
        #chech whether ego is turning
        # num of steers larger than 0.1
        num = 0
        for s in self.last_steers:
            if s > 0.10:
                num += 1
        if num > 10:
            self.status = 1
            self.steer_step += 1

        else:
            self.status = 0

        self.pid_metadata['status'] = self.status
        if SAVE_PATH is not None and self.step % 10 == 0:
            self.save(self.tick_data)

        return control
    
    def process_action(self, pred, command, speed, target_point):
        action = self._get_action_beta(pred['mu_branches'], pred['sigma_branches'].reshape(1,2))
        acc, steer = action[0]
        if acc >= 0.0:
            throttle = acc
            brake = 0.0
        else:
            throttle = 0.0
            brake = np.abs(acc)

        throttle = np.clip(throttle, 0, 1)
        steer = np.clip(steer, -1, 1)
        brake = np.clip(brake, 0, 1)

        metadata = {
            'speed': float(speed),
            'steer': float(steer),
            'throttle': float(throttle),
            'brake': float(brake),
            'command': command,
            'target_point': tuple(target_point[0]),
        }
        return steer, throttle, brake, metadata

    def _get_action_beta(self, alpha, beta):
        x = np.zeros_like(alpha)
        x[:, 1] += 0.5
        mask1 = (alpha > 1) & (beta > 1)
        x[mask1] = (alpha[mask1]-1) / (alpha[mask1]+beta[mask1]-2)

        mask2 = (alpha <= 1) & (beta > 1)
        x[mask2] = 0.0

        mask3 = (alpha > 1) & (beta <= 1)
        x[mask3] = 1.0

        # mean
        mask4 = (alpha <= 1) & (beta <= 1)
        x[mask4] = alpha[mask4] / np.clip((alpha[mask4]+beta[mask4]), a_min=1e-5, a_max=None)

        x = x * 2 - 1

        return x

    def control_pid(self, waypoints, velocity, target):
        ''' Predicts vehicle control with a PID controller.
        Args:
            waypoints (numpy.ndarray): output of self.plan()
            velocity (numpy.ndarray): speedometer input
        '''
        assert(waypoints.shape[0]==1)
        waypoints = waypoints[0]
        target = target.squeeze()

        # flip y (forward is negative in our waypoints)
        waypoints[:,1] *= -1
        target[1] *= -1

        # iterate over vectors between predicted waypoints
        num_pairs = len(waypoints) - 1
        best_norm = 1e5
        desired_speed = 0
        aim = waypoints[0]
        for i in range(num_pairs):
            # magnitude of vectors, used for speed
            desired_speed += np.linalg.norm(
                    waypoints[i+1] - waypoints[i]) * 2.0 / num_pairs

            # norm of vector midpoints, used for steering
            norm = np.linalg.norm((waypoints[i+1] + waypoints[i]) / 2.0)
            if abs(self.config.aim_dist-best_norm) > abs(self.config.aim_dist-norm):
                aim = waypoints[i]
                best_norm = norm

        aim_last = waypoints[-1] - waypoints[-2]

        angle = np.degrees(np.pi / 2 - np.arctan2(aim[1], aim[0])) / 90
        angle_last = np.degrees(np.pi / 2 - np.arctan2(aim_last[1], aim_last[0])) / 90
        angle_target = np.degrees(np.pi / 2 - np.arctan2(target[1], target[0])) / 90

        # choice of point to aim for steering, removing outlier predictions
        # use target point if it has a smaller angle or if error is large
        # predicted point otherwise
        # (reduces noise in eg. straight roads, helps with sudden turn commands)
        use_target_to_aim = np.abs(angle_target) < np.abs(angle)
        use_target_to_aim = use_target_to_aim or (np.abs(angle_target-angle_last) > self.config.angle_thresh and target[1] < self.config.dist_thresh)
        if use_target_to_aim:
            angle_final = angle_target
        else:
            angle_final = angle

        steer = self.turn_controller.step(angle_final)
        steer = np.clip(steer, -1.0, 1.0)

        speed = velocity[0]
        brake = desired_speed < self.config.brake_speed or (speed / desired_speed) > self.config.brake_ratio

        delta = np.clip(desired_speed - speed, 0.0, self.config.clip_delta)
        throttle = self.speed_controller.step(delta)
        throttle = np.clip(throttle, 0.0, self.config.max_throttle)
        throttle = throttle if not brake else 0.0

        metadata = {
            'speed': float(speed.astype(np.float64)),
            'steer': float(steer),
            'throttle': float(throttle),
            'brake': float(brake),
            'wp_4': tuple(waypoints[3].astype(np.float64)),
            'wp_3': tuple(waypoints[2].astype(np.float64)),
            'wp_2': tuple(waypoints[1].astype(np.float64)),
            'wp_1': tuple(waypoints[0].astype(np.float64)),
            'aim': tuple(aim.astype(np.float64)),
            'target': tuple(target.astype(np.float64)),
            'desired_speed': float(desired_speed.astype(np.float64)),
            'angle': float(angle.astype(np.float64)),
            'angle_last': float(angle_last.astype(np.float64)),
            'angle_target': float(angle_target.astype(np.float64)),
            'angle_final': float(angle_final.astype(np.float64)),
            'delta': float(delta.astype(np.float64)),
        }

        return steer, throttle, brake, metadata
    
    def save(self, tick_data):
        frame = self.step // 10
        # Convert float64 to uint8 and clamp values to 0-255 range
        img_data = tick_data["rgb"]
        # Scale and clamp values
        img_data = np.clip(img_data * 255.0, 0, 255).astype(np.uint8)
        PIL.Image.fromarray(img_data).save(self.save_path / 'rgb' / ('%04d.png' % frame))

        outfile = open(self.save_path / 'meta' / f'{frame:04d}.json', 'w')
        dict_value = {key: value.tolist() if isinstance(value, np.ndarray) else value for key, value in self.pid_metadata.items()}
        json.dump(dict_value, outfile, indent=4)