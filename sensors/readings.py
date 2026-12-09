"""Bind sensor and encoder inputs to the names in the mechanical handoff."""

from pathlib import Path

import numpy as np
import yaml


class RoverSensors:
    def __init__(self, model, parameters_path=None):
        if parameters_path is None:
            parameters_path = Path(__file__).with_name("config.yaml")
        with Path(parameters_path).open(encoding="utf-8") as stream:
            parameters = yaml.safe_load(stream)
        geometry = parameters["geometry"]
        interface = parameters["mjcf_interface"]
        self.wheel_joints = tuple(interface["wheel_joints"])
        self.steer_joints = tuple(interface["front_steer_joints"])
        self.radius_m = float(geometry["r_wheel_radius_m"])
        self.wheelbase_m = float(geometry["L_eff_effective_wheelbase_m"])
        self.track_m = float(geometry["B_track_width_m"])
        self.max_steer_rad = float(geometry["delta_max_front_steer_rad"])
        self.max_wheel_rad_s = float(parameters["dynamics"]["wheel_max_angular_speed_rad_s"])
        frames = parameters["coordinate_frames"]
        self.control_site = frames["control_origin_site_name"]
        rover_origin = np.asarray(frames["rover_body_initial_world_pos_m"])
        offset = np.asarray(frames["T_rover_to_control_origin"]["translation_m"])
        np.testing.assert_allclose(model.site(self.control_site).pos, offset, atol=1e-9)
        np.testing.assert_allclose(model.body("rover").pos, rover_origin, atol=1e-9)
        self.initial_pose = np.r_[rover_origin[:2] + offset[:2], 0.0]
        wheels = np.array([geometry["wheel_centers_in_rover_frame_m"][name]
                           for name in self.wheel_joints])
        self.wheels_in_base = wheels[:, :2] - offset[:2]
        self._wheel_qpos = [int(model.joint(name).qposadr[0]) for name in self.wheel_joints]
        self._wheel_qvel = [int(model.joint(name).dofadr[0]) for name in self.wheel_joints]
        self._steer_qpos = [int(model.joint(name).qposadr[0]) for name in self.steer_joints]

        self.lidar_site = parameters["sensors"]["lidar_front_top"]["site_name"]
        for name in ("lidar_front_top", "lidar_front_down", "lidar_rear", "imu_site"):
            item = parameters["sensors"][name]
            np.testing.assert_allclose(model.site(item["site_name"]).pos,
                                       item["pos_in_rover_frame_m"], atol=1e-9)
        for name in ("camera_front", "camera_rear"):
            item = parameters["sensors"][name]
            camera = model.camera(item["camera_name"])
            np.testing.assert_allclose(camera.pos, item["pos_in_rover_frame_m"], atol=1e-9)
            np.testing.assert_allclose(camera.fovy, item["fovy_deg"], atol=1e-9)
        for name in (self.lidar_site, "imu_site", self.control_site):
            # These frames share vehicle axes. The other two LiDARs are directional.
            np.testing.assert_allclose(model.site(name).quat, [1, 0, 0, 0], atol=1e-9)
        self.lidar_in_base = np.r_[model.site(self.lidar_site).pos[:2] - offset[:2], 0.0]
        for name in ("imu_acc", "imu_gyro"):
            model.sensor(name)

    def read_imu(self, data):
        """Return (specific force in m/s², angular velocity in rad/s)."""
        return data.sensor("imu_acc").data.copy(), data.sensor("imu_gyro").data.copy()

    def read_encoders(self, data):
        """Return (six wheel positions in rad, six wheel speeds in rad/s, two steer angles in rad)."""
        return data.qpos[self._wheel_qpos], data.qvel[self._wheel_qvel], data.qpos[self._steer_qpos]
