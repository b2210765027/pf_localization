#!/usr/bin/env python3
import numpy as np
import rospy
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseArray, Pose, Quaternion, PoseStamped, PoseStamped as PoseStampedMsg
from visualization_msgs.msg import MarkerArray, Marker
from apriltag_ros.msg import AprilTagDetectionArray
from math import cos, sin, atan2, sqrt

class ParticleFilter:
    def __init__(self):
        rospy.init_node('particle_filter_node', anonymous=True)
        self.num_particles = 300
        self.particles = np.zeros((self.num_particles, 3))
        self.weights = np.ones(self.num_particles) / self.num_particles
        self.particles[:, 0] = np.random.uniform(-3, 3, self.num_particles)
        self.particles[:, 1] = np.random.uniform(-2, 2, self.num_particles)
        self.particles[:, 2] = np.random.uniform(0, 2*np.pi, self.num_particles)
        self.sigma_x, self.sigma_y, self.sigma_theta = 0.05, 0.05, 0.1
        self.tag_poses = np.array([[-2.92, -0.50], [-2.92, 1.40], [2.92, -1.30], [2.92, 0.80], [-1.00, -1.92], [2.20, -1.92], [-2.00, 1.92], [0.50, 1.92]])
        self.room_half_x = 3.0
        self.room_half_y = 2.0
        self.max_path_points = 3000
        self.last_odom = None
        self.odom_x = self.odom_y = self.odom_theta = 0
        rospy.Subscriber('/odom', Odometry, self.odom_callback)
        rospy.Subscriber('/tag_detections', AprilTagDetectionArray, self.tag_callback)
        self.particles_pub = rospy.Publisher('/particle_cloud', PoseArray, queue_size=10)
        self.markers_pub = rospy.Publisher('/visualization_markers', MarkerArray, queue_size=10)
        self.estimate_pub = rospy.Publisher('/estimated_pose', PoseStamped, queue_size=10)
        self.odom_path_pub = rospy.Publisher('/odom_path', Path, queue_size=10)
        self.filter_path_pub = rospy.Publisher('/filter_path', Path, queue_size=10)
        self.detections = []
        self.last_detection_time = rospy.Time(0)
        self.last_no_detection_warn = rospy.Time(0)
        self.odom_path = Path()
        self.filter_path = Path()
        self.odom_path.header.frame_id = 'map'
        self.filter_path.header.frame_id = 'map'
        rospy.Timer(rospy.Duration(0.2), self.update)
    
    def odom_callback(self, msg):
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        theta = atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        if self.last_odom is None:
            self.last_odom = (x, y, theta)
            return
        dx, dy = x - self.last_odom[0], y - self.last_odom[1]
        dtheta = theta - self.last_odom[2]
        while dtheta > np.pi: dtheta -= 2*np.pi
        while dtheta < -np.pi: dtheta += 2*np.pi
        self.odom_x, self.odom_y, self.odom_theta = self.odom_x + dx, self.odom_y + dy, self.odom_theta + dtheta
        self._append_path(self.odom_path, self.odom_x, self.odom_y)
        self.propagate_particles(dx, dy, dtheta, self.last_odom[2])
        self.last_odom = (x, y, theta)
    
    def propagate_particles(self, dx, dy, dtheta, prev_theta):
        delta_trans = sqrt(dx * dx + dy * dy)
        delta_rot1 = atan2(dy, dx) - prev_theta if delta_trans > 1e-6 else 0.0
        delta_rot2 = dtheta - delta_rot1
        delta_rot1 = self.normalize_angle(delta_rot1)
        delta_rot2 = self.normalize_angle(delta_rot2)
        for i in range(self.num_particles):
            nx, ny, nt = np.random.normal(0, self.sigma_x), np.random.normal(0, self.sigma_y), np.random.normal(0, self.sigma_theta)
            theta = self.particles[i, 2]
            self.particles[i, 0] += delta_trans * cos(theta + delta_rot1) + nx
            self.particles[i, 1] += delta_trans * sin(theta + delta_rot1) + ny
            self.particles[i, 2] = self.normalize_angle(theta + delta_rot1 + delta_rot2 + nt)
            self._keep_particle_in_room(i)
    
    def tag_callback(self, msg):
        """Extract tag pose detections from AprilTagDetectionArray"""
        try:
            detections = []
            for detection in msg.detections:
                pose = detection.pose.pose.pose
                x_cam = pose.position.x
                y_cam = pose.position.y
                z_cam = pose.position.z
                detections.append((x_cam, y_cam, z_cam))
            
            if len(detections) > 0 and len(self.detections) == 0:
                rospy.loginfo(f"[PF] First detection received! {len(detections)} tags visible")
            
            self.detections = detections
            self.last_detection_time = rospy.Time.now()
        except Exception as e:
            rospy.logerr(f"[PF] tag_callback error: {e}")
            self.detections = []
    
    def compute_likelihood(self, particle, detection):
        """
        Compute p(z | x) for multi-hypothesis sensor model.
        
        - particle = (px, py, ptheta) in world frame
        - detection = (x_cam, y_cam, z_cam) in camera frame
        
        For each known world tag, compute expected detection if particle correct,
        then return Gaussian likelihood on bearing and range.
        """
        px, py, ptheta = particle
        x_cam_obs, y_cam_obs, z_cam_obs = detection[:3]
        
        # apriltag_ros outputs pose in camera optical frame:
        #   x = right, y = down, z = forward
        # Convert to a 2D robot-like measurement (x forward, y left):
        #   forward ~= z_optical, left ~= -x_optical.
        range_obs = sqrt(z_cam_obs**2 + x_cam_obs**2)
        if range_obs < 0.1 or range_obs > 5.0:  # Out of reasonable range
            return 0.0

        bearing_obs = atan2(-x_cam_obs, z_cam_obs)
        
        # Camera is offset forward from robot center
        cam_offset_x = 0.125 * cos(ptheta)
        cam_offset_y = 0.125 * sin(ptheta)
        cam_x_world = px + cam_offset_x
        cam_y_world = py + cam_offset_y
        
        likelihood = 0.0
        
        # Multi-hypothesis: sum over all 8 known tag positions
        for tx, ty in self.tag_poses:
            # Vector from camera to tag in world frame
            dx_world = tx - cam_x_world
            dy_world = ty - cam_y_world
            
            # Expected distance to this tag
            dist_expected = sqrt(dx_world**2 + dy_world**2)
            if dist_expected < 0.1 or dist_expected > 5.0:
                continue
            
            # Expected bearing: angle to tag in world, minus robot heading
            angle_world = atan2(dy_world, dx_world)
            bearing_expected = self.normalize_angle(angle_world - ptheta)
            
            # Bearing error (should be close to 0 if particle correct)
            bearing_error = self.normalize_angle(bearing_obs - bearing_expected)
            
            # Range error in the horizontal plane.
            range_error = range_obs - dist_expected
            
            # Gaussian likelihoods. Slightly sharper than before to force convergence.
            bearing_like = np.exp(-0.5 * (bearing_error / 0.10)**2)
            range_like = np.exp(-0.5 * (range_error / 0.20)**2)
            
            likelihood += bearing_like * range_like
        
        # Normalize by number of tags for multi-hypothesis
        return likelihood / len(self.tag_poses)
    
    def update_weights(self):
        """Update weights based on tag detections"""
        if not self.detections:
            return
        
        # Accumulate likelihood across all detections
        for i in range(self.num_particles):
            likelihood = 0.0
            for detection in self.detections:
                likelihood += self.compute_likelihood(self.particles[i], detection)
            
            # Always apply a minimum likelihood to avoid a frozen uniform distribution.
            self.weights[i] *= max(likelihood, 1e-12)
        
        # Normalize weights
        weight_sum = np.sum(self.weights)
        if weight_sum > 0:
            self.weights = self.weights / weight_sum
        else:
            # Degenerate: reset to uniform
            self.weights = np.ones(self.num_particles) / self.num_particles
            rospy.logwarn("[PF] All weights degenerate, reset to uniform")
    
    def resample(self):
        if np.max(self.weights) < 1e-10:
            self.weights = np.ones(self.num_particles) / self.num_particles
            return
        indices = np.random.choice(self.num_particles, size=self.num_particles, p=self.weights)
        self.particles = self.particles[indices].copy()
        self.weights = np.ones(self.num_particles) / self.num_particles
        for i in range(self.num_particles):
            self._keep_particle_in_room(i)
    
    def publish_particles(self):
        pa = PoseArray()
        pa.header.frame_id, pa.header.stamp = "map", rospy.Time.now()
        for i in range(self.num_particles):
            pose = Pose()
            pose.position.x, pose.position.y = self.particles[i, 0], self.particles[i, 1]
            pose.orientation = self.euler_to_quaternion(0, 0, self.particles[i, 2])
            pa.poses.append(pose)
        self.particles_pub.publish(pa)
    
    def publish_estimate(self):
        est_x = np.sum(self.particles[:, 0] * self.weights)
        est_y = np.sum(self.particles[:, 1] * self.weights)
        est_theta = np.arctan2(np.sum(np.sin(self.particles[:, 2]) * self.weights), np.sum(np.cos(self.particles[:, 2]) * self.weights))
        self._append_path(self.filter_path, est_x, est_y)
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = rospy.Time.now()
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = est_x, est_y, 0
        pose.pose.orientation = self.euler_to_quaternion(0, 0, est_theta)
        self.estimate_pub.publish(pose)
        self.filter_path.header.stamp = rospy.Time.now()
        self.filter_path_pub.publish(self.filter_path)
    
    def publish_markers(self):
        ma = MarkerArray()
        wall_specs = [
            (-3.0, 0.0, 0.5, 0.1, 4.0, 1.0),
            (3.0, 0.0, 0.5, 0.1, 4.0, 1.0),
            (0.0, 2.0, 0.5, 6.2, 0.1, 1.0),
            (0.0, -2.0, 0.5, 6.2, 0.1, 1.0),
        ]
        for i, (x, y, z, sx, sy, sz) in enumerate(wall_specs):
            m = Marker()
            m.header.frame_id, m.id, m.type, m.action = "map", 1000 + i, Marker.CUBE, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
            m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
            m.color.r, m.color.g, m.color.b, m.color.a = 0.8, 0.8, 0.8, 0.25
            ma.markers.append(m)
        for i, tag_pos in enumerate(self.tag_poses):
            m = Marker()
            m.header.frame_id, m.id, m.type, m.action = "map", i, Marker.CUBE, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = tag_pos[0], tag_pos[1], 0.4
            m.scale.x, m.scale.y, m.scale.z = 0.16, 0.16, 0.03
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.0, 0.0, 0.8
            ma.markers.append(m)
        self.markers_pub.publish(ma)
    
    def update(self, event):
        # Drop stale detections if the detector stopped publishing recently.
        if (rospy.Time.now() - self.last_detection_time).to_sec() > 0.5:
            self.detections = []
            if (rospy.Time.now() - self.last_no_detection_warn).to_sec() > 2.0:
                rospy.logwarn("[PF] No fresh tag detections in last 0.5s; running prediction-only")
                self.last_no_detection_warn = rospy.Time.now()

        self.update_weights()
        if self.detections:
            self.resample()
        self.publish_particles()
        self.publish_estimate()
        self.publish_markers()
        self._publish_path(self.odom_path_pub, self.odom_path)
        self._publish_path(self.filter_path_pub, self.filter_path)

    def _append_path(self, path_msg, x, y):
        pose = PoseStampedMsg()
        pose.header.frame_id = "map"
        pose.header.stamp = rospy.Time.now()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.05
        pose.pose.orientation.w = 1.0
        path_msg.poses.append(pose)
        if len(path_msg.poses) > self.max_path_points:
            path_msg.poses = path_msg.poses[-self.max_path_points:]

    def _publish_path(self, publisher, path_msg):
        path_msg.header.stamp = rospy.Time.now()
        publisher.publish(path_msg)

    def _keep_particle_in_room(self, index):
        self.particles[index, 0] = float(np.clip(self.particles[index, 0], -self.room_half_x + 0.05, self.room_half_x - 0.05))
        self.particles[index, 1] = float(np.clip(self.particles[index, 1], -self.room_half_y + 0.05, self.room_half_y - 0.05))

    @staticmethod
    def normalize_angle(angle):
        while angle > np.pi:
            angle -= 2 * np.pi
        while angle < -np.pi:
            angle += 2 * np.pi
        return angle
    
    @staticmethod
    def euler_to_quaternion(roll, pitch, yaw):
        qx = sin(roll/2)*cos(pitch/2)*cos(yaw/2) - cos(roll/2)*sin(pitch/2)*sin(yaw/2)
        qy = cos(roll/2)*sin(pitch/2)*cos(yaw/2) + sin(roll/2)*cos(pitch/2)*sin(yaw/2)
        qz = cos(roll/2)*cos(pitch/2)*sin(yaw/2) - sin(roll/2)*sin(pitch/2)*cos(yaw/2)
        qw = cos(roll/2)*cos(pitch/2)*cos(yaw/2) + sin(roll/2)*sin(pitch/2)*sin(yaw/2)
        return Quaternion(qx, qy, qz, qw)

if __name__ == '__main__':
    pf = ParticleFilter()
    rospy.spin()
