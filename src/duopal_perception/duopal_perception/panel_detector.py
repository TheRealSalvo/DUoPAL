"""Panel pose from the depth point cloud of the robot's own head camera."""
import math

import numpy as np
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker, MarkerArray

from duopal_perception.detector import Detector, label, line, run, yaw_of
from duopal_perception.panel_fit import LENGTH, THICKNESS, WIDTH, NotFound, fit_panel

# Box around the expected station, in the station frame: half length, half width, height band.
CROP = (0.8, 0.5)
HEIGHT = (-0.04, 0.06)
# Pixels next to the image border, where the view cuts the panel.
BORDER = 4


class PanelDetector(Detector):
    source = (PointCloud2, 'head_front_camera/depth/points')

    def __init__(self):
        super().__init__('panel_detector', 'panel')
        self.size = (0.0, 0.0)

    def head_target(self):
        return np.array([*self.station_in_base()[:2, 3], self.config['panel_z']])

    def measure(self, msg):
        offsets = {f.name: f.offset for f in msg.fields}
        raw = np.frombuffer(msg.data, np.uint8).reshape(-1, msg.point_step)
        cloud = np.stack([raw[:, offsets[c]:offsets[c] + 4].copy().view(np.float32)[:, 0]
                          for c in 'xyz'], axis=1).astype(float)
        base = f'{self.ns}/base_footprint'
        camera = self.transform(base, msg.header.frame_id, msg.header.stamp)
        station = self.station_in_base()
        index = np.flatnonzero(np.isfinite(cloud).all(axis=1))
        points = cloud[index] @ camera[:3, :3].T + camera[:3, 3]
        local = (points[:, :2] - station[:2, 3]) @ station[:2, :2]
        height = points[:, 2] - self.config['panel_z']
        keep = ((np.abs(local[:, 0]) < CROP[0]) & (np.abs(local[:, 1]) < CROP[1])
                & (height > HEIGHT[0]) & (height < HEIGHT[1]))
        u, v = index[keep] % msg.width, index[keep] // msg.width
        clipped = ((u < BORDER) | (u >= msg.width - BORDER)
                   | (v < BORDER) | (v >= msg.height - BORDER))
        try:
            (x, y, z, yaw), self.size, error = fit_panel(points[keep], clipped, yaw_of(station))
        except NotFound as e:
            self.problem = f'panel not found: {e}'
            return None
        odom = self.transform(f'{self.ns}/odom', base, msg.header.stamp)
        p = odom @ (x, y, z, 1.0)
        self.eye = (odom @ camera)[:3, 3]
        self.draw(msg, raw, offsets, camera, x, y, z, yaw)
        return (p[0], p[1], p[2], yaw + yaw_of(odom)), error

    def draw(self, msg, raw, offsets, camera, x, y, z, yaw):
        """Colour image of the cloud with the fitted rectangle projected on it."""
        if self.camera is None or 'rgb' not in offsets:
            return
        # The packed colour is stored blue first.
        image = raw[:, offsets['rgb']:offsets['rgb'] + 3][:, ::-1].reshape(msg.height, msg.width, 3)
        c, s = math.cos(yaw), math.sin(yaw)
        corners = np.array([(x + c * a - s * b, y + s * a + c * b, z + THICKNESS / 2)
                            for a, b in ((LENGTH / 2, WIDTH / 2), (LENGTH / 2, -WIDTH / 2),
                                         (-LENGTH / 2, -WIDTH / 2), (-LENGTH / 2, WIDTH / 2))])
        inverse = np.linalg.inv(camera)
        local = corners @ inverse[:3, :3].T + inverse[:3, 3]
        if (local[:, 0] < 0.1).any():
            return
        k = self.camera
        outline = np.stack([k[0, 2] - k[0, 0] * local[:, 1] / local[:, 0],
                            k[1, 2] - k[1, 1] * local[:, 2] / local[:, 0]], axis=1)
        self.view = (image.copy(), outline, 'PANEL detected %.3f x %.3f m' % tuple(self.size))

    def describe(self):
        return 'panel found, outline %.3f x %.3f m' % tuple(self.size)

    def markers(self, pose):
        marker = Marker(header=pose.header, ns=f'{self.ns}/panel', type=Marker.CUBE,
                        pose=pose.pose)
        marker.scale.x, marker.scale.y, marker.scale.z = LENGTH, WIDTH, THICKNESS
        colour = marker.color
        colour.r, colour.g, colour.a = (1.0, 0.0, 0.7) if self.ns == 'tiago_1' else (1.0, 0.6, 0.7)
        position = np.array([pose.pose.position.x, pose.pose.position.y, pose.pose.position.z])
        yaw = 2 * math.atan2(pose.pose.orientation.z, pose.pose.orientation.w)
        c, s = math.cos(yaw), math.sin(yaw)
        corners = [position + (c * a - s * b, s * a + c * b, 0.01)
                   for a, b in ((0.5, 0.2), (0.5, -0.2), (-0.5, -0.2), (-0.5, 0.2), (0.5, 0.2))]
        side = 0.55 if self.ns == 'tiago_1' else 0.75
        return MarkerArray(markers=[
            marker, line(pose.header, f'{self.ns}/panel', 1, corners, 0.035),
            line(pose.header, f'{self.ns}/panel', 2, [self.eye, position], 0.012),
            label(pose.header, f'{self.ns}/panel', 3, position + (0.0, side, 0.3),
                  f'{self.ns}: panel detected')])


def main():
    run(PanelDetector)
