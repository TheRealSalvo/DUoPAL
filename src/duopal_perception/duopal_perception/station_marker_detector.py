"""Station pose from the ArUco markers on the short faces of the stand base."""
import math

import cv2
import numpy as np
from sensor_msgs.msg import CameraInfo, Image
from visualization_msgs.msg import Marker, MarkerArray

from duopal_perception.detector import Detector, run, yaw_of

# Marker side in the image below which the pose is not used, and the reprojection limit [px].
MIN_SIDE = 12.0
MAX_REPROJECTION = 1.5


class StationMarkerDetector(Detector):
    source = (Image, 'head_front_camera/rgb/image_raw')

    def __init__(self):
        super().__init__('station_marker_detector', 'station')
        self.markers_config = self.config['markers']
        self.dictionary = cv2.aruco.getPredefinedDictionary(
            getattr(cv2.aruco, self.markers_config['dictionary']))
        self.parameters = cv2.aruco.DetectorParameters_create()
        self.parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        # Keeps the black square apart from the outline of the white plate around it.
        self.parameters.minMarkerDistanceRate = 0.01
        half = self.markers_config['size'] / 2
        self.corners = np.array([[-half, half, 0], [half, half, 0],
                                 [half, -half, 0], [-half, -half, 0]], np.float32)
        self.camera = None
        self.seen = None
        self.create_subscription(CameraInfo, 'head_front_camera/camera_info', self.on_info, 1,
                                 callback_group=self.group)

    def on_info(self, msg):
        self.camera = np.array(msg.k).reshape(3, 3)

    def facing_marker(self):
        """Marker (position, outward heading) on the face turned towards the robot."""
        station = self.station_in_base()

        def facing(entry):
            x, y, yaw = entry
            position = station @ (x, y, 0.0, 1.0)
            normal = station[:2, :2] @ (math.cos(yaw), math.sin(yaw))
            return -float(normal @ position[:2]) / np.linalg.norm(position[:2])
        marker = max(self.markers_config[self.station].values(), key=facing)
        return station @ (marker[0], marker[1], self.markers_config['z'], 1.0)

    def head_target(self):
        return self.facing_marker()[:3]

    def measure(self, msg):
        if self.camera is None:
            self.problem = 'no camera_info'
            return None
        image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
        gray = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY if msg.encoding == 'rgb8'
                            else cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary,
                                                  parameters=self.parameters)
        known = self.markers_config[self.station]
        found = [(c.reshape(4, 2), int(i)) for c, i in
                 zip(corners, ids.ravel() if ids is not None else []) if int(i) in known]
        self.problem = f'no marker of station {self.station} in the image'
        if not found:
            return None
        pixels, ident = max(found, key=lambda f: cv2.contourArea(f[0].astype(np.float32)))
        side = math.sqrt(cv2.contourArea(pixels.astype(np.float32)))
        if side < MIN_SIDE:
            self.problem = f'marker {ident} too small, {side:.0f} px'
            return None
        odom = self.transform(f'{self.ns}/odom',
                              f'{self.ns}/head_front_camera_color_optical_frame',
                              msg.header.stamp)
        count, rotations, translations, errors = cv2.solvePnPGeneric(
            self.corners, pixels.astype(np.float32), self.camera, None,
            flags=cv2.SOLVEPNP_IPPE_SQUARE)
        # The two solutions of a small marker differ in tilt; the stand faces are vertical.
        solutions = []
        for r, t, e in zip(rotations, translations, np.ravel(errors)):
            normal = odom[:3, :3] @ cv2.Rodrigues(r)[0][:, 2]
            solutions.append((abs(normal[2]), float(e), normal, t.ravel()))
        _, error, normal, position = min(solutions, key=lambda s: s[0])
        if error > MAX_REPROJECTION:
            self.problem = f'marker {ident} reprojection {error:.1f} px'
            return None
        centre = odom @ np.append(position, 1.0)
        x, y, yaw = known[ident]
        station_yaw = math.atan2(normal[1], normal[0]) - yaw
        c, s = math.cos(station_yaw), math.sin(station_yaw)
        self.seen = (ident, side, float(np.linalg.norm(position)))
        return (centre[0] - c * x + s * y, centre[1] - s * x - c * y, 0.0, station_yaw), error

    def describe(self):
        return 'marker %d, %.0f px, range %.2f m' % self.seen

    def markers(self, pose):
        out = MarkerArray()
        frame = Marker(header=pose.header, ns=f'{self.ns}/station', type=Marker.ARROW,
                       pose=pose.pose)
        frame.scale.x, frame.scale.y, frame.scale.z = 0.5, 0.04, 0.04
        text = Marker(header=pose.header, ns=f'{self.ns}/station', id=1,
                      type=Marker.TEXT_VIEW_FACING, text=f'{self.ns}: station {self.station}')
        text.pose.position.x, text.pose.position.y = pose.pose.position.x, pose.pose.position.y
        text.pose.position.z = 0.05 if self.ns == 'tiago_1' else 0.2
        text.scale.z = 0.12
        for marker in (frame, text):
            colour = marker.color
            colour.r, colour.g, colour.a = (1.0, 0.0, 1.0) if self.ns == 'tiago_1' else (1.0, 0.6, 1.0)
            out.markers.append(marker)
        return out


def main():
    run(StationMarkerDetector)
