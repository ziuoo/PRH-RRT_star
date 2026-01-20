#!/usr/bin/env python3

import os
import yaml
import rospy as rp
import numpy as np

from std_srvs.srv import SetBool
from std_msgs.msg import ColorRGBA
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Odometry, Path, OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray

#%% ROS Initialization
class CPRHRRTStar:
    """PRH-RRT* base class for path planning."""

#%% ROS Initialization
    def __init__(self):
        pass

    def init_variables(self):
        """Initialize ROS parameters and variables."""
        self.has_map = False
        self.has_gpp = False
        self.has_state = False
        self.has_index = False
        self.has_lpp = False

        self.waypoint_index = 0
        self.tree_count = 0

        self.tree = np.array([np.zeros(6)])

        self.localmap = OccupancyGrid()
        self.global_path = Path()
        self.odom = Odometry()

        yaml_file = os.path.join(os.path.dirname(__file__), "parameters.yaml")
        with open(yaml_file, 'r') as file:
            self.param = yaml.safe_load(file)
        
    def init_pubsub(self):
        """Initialize ROS publishers and subscribers."""
        rp.wait_for_message('/rover/global_path', Path)
        rp.wait_for_message('/rover/odom', Odometry)
        rp.wait_for_message('/rover/local_map', OccupancyGrid)
        rp.wait_for_message('/rover/waypoint_idx', Marker)

        rp.Subscriber('/rover/global_path', Path, self.callback_global_path)
        rp.Subscriber('/rover/odom', Odometry, self.callback_rover_odom)
        rp.Subscriber('/rover/local_map', OccupancyGrid, self.callback_localmap)
        rp.Subscriber('/rover/waypoint_idx', Marker, self.callback_waypoint_idx)

        self.pub_local_path_ = rp.Publisher('/rover/local_path', Path,
                                            queue_size=1)
        self.pub_tree_ = rp.Publisher('/rover/tree', MarkerArray, queue_size=1)

        self.srv_stop_flag_ = rp.ServiceProxy('/rover/stop_flag', SetBool)

#%% Message Callbacks        
    def callback_global_path(self, data: Path):
        """Receive global path message."""
        self.global_path = data
        self.has_gpp = True

    def callback_rover_odom(self, data: Odometry):
        """Receive rover odometry message."""
        self.odom = data
        self.has_state = True

    def callback_localmap(self, data: OccupancyGrid):
        """Receive local map message."""
        self.localmap = data
        self.has_map = True

    def callback_waypoint_idx(self, data: Marker):
        """Receive waypoint index marker."""
        self.waypoint_index = data.id
        self.has_index = True

#%% Basic RRT_star Functions        
    def nearest(self, tree, q_rand):
        """Find nearest tree node to random sample."""
        distances = np.linalg.norm(tree[:, 0:2] - q_rand, axis=1)
        min_idx = np.argmin(distances)
        return tree[min_idx, :]
    
    def find_near_nodes(self, tree, q_apf, q_cur, localmap):
        """Find tree nodes within neighbor radius."""
        q_nears = []
        for i in range(len(tree)):
            node_dist = np.linalg.norm(q_apf[0:2] - tree[i, 0:2])
            if self.collision_check(tree[i, 0:2], q_apf, q_cur, localmap) \
                    and 0.01 < node_dist \
                    and node_dist <= self.param["radius"]:
                q_nears.append(tree[i, :])

        return np.array(q_nears) if q_nears else np.array([]).reshape(0, 6)
    
    def find_best_parent(self, q_nears, q_apf):
        """Find best parent node minimizing path length."""
        best_cost = q_apf[2]
        best_parent_index = q_apf[5]

        for i in range(len(q_nears)):
            q_near = np.array([q_nears[i, 0], q_nears[i, 1]])
            q_near_cost = q_nears[i, 2]
            cost_near = np.linalg.norm(q_near - q_apf[0:2]) + q_near_cost

            if cost_near < best_cost:
                best_cost = cost_near
                best_parent_index = q_nears[i, 5]

        return best_cost, best_parent_index
    
    def rewire(self, tree, q_nears, q_bias):
        """Rewire tree to optimize path lengths."""
        result_tree = tree

        for i in range(len(q_nears)):
            cost_near = np.linalg.norm(q_nears[i, 0:2] - q_bias[0:2]) \
                + q_bias[2]

            if cost_near and cost_near < q_nears[i, 2]:
                tree_local_index = np.where(result_tree[:, 4] == q_nears[i, 4])
                result_tree[tree_local_index, 2] = cost_near
                result_tree[tree_local_index, 5] = q_bias[4]

        return result_tree
    
#%% Generate APF Node Functions
    def generate_apf_node(self, q_cur, q_nearest, q_rand, localmap,
                          global_path, waypoint_index, tree_count):
        """Generate APF-based node with attractive and repulsive forces."""
        w_d_idx = self.find_desired_waypoint(q_nearest, global_path, waypoint_index)
        w_d = np.array([global_path[w_d_idx].pose.position.x,
                        global_path[w_d_idx].pose.position.y])
        goal_dist = np.linalg.norm(q_nearest[0:2] - w_d)
        f_att = self.param["xi"] * (w_d - q_nearest[0:2]) / goal_dist

        f_obs, u_obs = self.calculate_total_obstacle_force(q_cur, q_nearest,
                                                             localmap)
        if np.all(f_obs == 0):
            f_rep = np.array([0, 0])
        else:
            f_rep = self.param["eta"] * f_obs / np.linalg.norm(f_obs, 2)

        rand_dist = np.linalg.norm(q_nearest[0:2] - q_rand)
        f_rand = self.param["delta"] * (q_rand - q_nearest[0:2]) / rand_dist

        d_att = self.calculate_attractive_perpendicular_distance(
            q_nearest, waypoint_index, w_d_idx)

        if d_att <= self.param["att_thr"] and u_obs == 0.0:
            f_total = f_att
        else:
            f_total = f_att + f_rand - f_rep

        coord = q_nearest[0:2] + self.param["epsilon"] * \
                f_total / np.linalg.norm(f_total, 2)
        path_len = np.linalg.norm(q_nearest[0:2] - coord) + q_nearest[2]
        node_idx = tree_count + 1
        parent_idx = q_nearest[4]

        q_apf = np.array([coord[0], coord[1], path_len, w_d_idx,
                          node_idx, parent_idx])
        return q_apf
    
    def calculate_total_obstacle_force(self, q_cur, q_nearest, localmap):
        """Calculate total repulsive force from obstacles."""
        map_w = localmap.info.width
        map_h = localmap.info.height
        origin_x = localmap.info.origin.position.x
        origin_y = localmap.info.origin.position.y
        resolution = localmap.info.resolution
        map_data = np.array(localmap.data)

        q_nearest_local = self.global_to_local(q_nearest[0], q_nearest[1],
                                                q_cur)

        obs_idx = np.where(map_data == 100)[0]

        grid_y = obs_idx // map_w
        grid_x = obs_idx % map_w

        local_x = grid_x * resolution + origin_x
        local_y = grid_y * resolution + origin_y

        distances = np.sqrt((local_x - q_nearest_local[0]) ** 2 +
                            (local_y - q_nearest_local[1]) ** 2)

        d_obs = self.param["d_obs"]
        within_obs = distances <= d_obs
        local_x = local_x[within_obs]
        local_y = local_y[within_obs]
        within_dist = distances[within_obs]

        energy_obs = distances <= d_obs + 0.4
        energy_dist = distances[energy_obs]

        forces = np.array([(1/d_obs - 1/d) * (1/(d**2)) *
                           (q_nearest_local[:2] - np.array([x, y]))
                           for x, y, d in zip(local_x, local_y,
                                              within_dist)])
        energy = np.array([(e**2)/np.exp(e) for e in energy_dist])

        f_obs = np.sum(forces, axis=0)
        u_obs = np.sum(energy, axis=0)

        return f_obs, u_obs
    
    def calculate_gaussian_mean(self, local_path):
        """Calculate Gaussian distribution mean from local path."""
        path_len = 0
        p_mean = local_path[0, 0:2]

        for i in range(1, len(local_path)):
            dist_edge = np.linalg.norm(local_path[i, 0:2] -
                                       local_path[i-1, 0:2])
            path_len = path_len + dist_edge
            p_mean = local_path[i, 0:2]

            if path_len > self.param["gausian_mean_dist"]:
                break

        return p_mean
    
    def find_desired_waypoint(self, p_nearest, global_path, waypoint_index):
        """Find desired waypoint for APF biasing."""
        w_k = np.array([global_path[waypoint_index].pose.position.x,
                        global_path[waypoint_index].pose.position.y])
        w_k_idx = waypoint_index
        min_dist = np.linalg.norm(p_nearest[0:2] - w_k)

        gpp_range = w_k_idx + self.param["wp_range"]
        if gpp_range >= len(global_path) - 1:
            gpp_range = len(global_path) - 1

        for i in range(waypoint_index, gpp_range):
            wp_i = np.array([global_path[i].pose.position.x,
                            global_path[i].pose.position.y])
            dist = np.linalg.norm(p_nearest[0:2] - wp_i)

            if dist < min_dist:
                w_k_idx = i
                w_k = np.array([global_path[i].pose.position.x,
                               global_path[i].pose.position.y])

        d_w = self.calculate_desired_perpendicular_distance(
            w_k, global_path, w_k_idx)
        d_n = self.calculate_desired_perpendicular_distance(
            p_nearest, global_path, w_k_idx)
        err_dist = d_n - d_w

        if err_dist >= -0.3:
            if w_k_idx >= len(global_path) - 1:
                w_d_idx = w_k_idx
            else:
                w_d_idx = w_k_idx + 1
        else:
            w_d_idx = w_k_idx

        return w_d_idx
    
#%% Collision Check Function
    def collision_check(self, point1, point2, state, localmap):
        """Check collision between two points using occupancy grid."""
        p1 = point1
        p2 = point2

        map_w = localmap.info.width
        map_h = localmap.info.height
        origin_x = localmap.info.origin.position.x
        origin_y = localmap.info.origin.position.y
        resolution = localmap.info.resolution

        free = True
        theta = np.arctan2((p2[1] - p1[1]), (p2[0] - p1[0]))
        theta = self.normalize_angle(theta)
        end_dist = np.linalg.norm(p1[0:2] - p2[0:2])
        for step in np.arange(0, end_dist, self.param["obs_checksize"]):
            check_x = p1[0] + np.cos(theta) * step
            check_y = p1[1] + np.sin(theta) * step

            local_x, local_y = self.global_to_local(check_x, check_y, state)

            grid_x = (local_x - origin_x) / resolution
            grid_y = (local_y - origin_y) / resolution

            grid_x = min(max(grid_x, 1), map_w - 1)
            grid_y = min(max(grid_y, 1), map_h - 1)

            cost_obs = localmap.data[int((round(grid_y) * map_w) +
                                          round(grid_x))]

            local_end_x, local_end_y = self.global_to_local(p2[0], p2[1],
                                                            state)
            grid_end_x = (local_end_x - origin_x) / resolution
            grid_end_y = (local_end_y - origin_y) / resolution
            grid_end_y = min(max(grid_end_y, 1), map_h - 1)
            grid_end_x = min(max(grid_end_x, 1), map_w - 1)
            cost_end = localmap.data[int((round(grid_end_y) * map_w) + round(grid_end_x))]
            
            if cost_obs == 100 or cost_end == 100:
                free = False
                break
            else:
                pass
            
        return free
    
#%% Tree Trim Functions
    def horizon_trim(self, tree, local_path):
        """Remove nodes outside horizon from tree."""
        tree_copy = tree
        remove_done = False
        remove_list = [local_path[0, :]]
        tmp_remove_list = [local_path[0, :]]
        
        for i in range(1):
            for j in range(len(tree_copy)):
                if local_path[i, 4] == tree_copy[j, 5]:
                    remove_list.append(tree_copy[j, :])
                    
        for k in range(len(local_path)):
            remove_list = [node for node in remove_list if node[4] != local_path[k, 4]]

        remove_array = np.array(remove_list) if remove_list else np.array([]).reshape(0, 6)
        tree_copy = self.remove_node(tree_copy, remove_array)

        while remove_done == False:
            tmp_remove_list = []
            
            for l in range(len(remove_array)):
                for m in range(len(tree_copy)):
                    if remove_array[l, 4] == tree_copy[m, 5]:
                        tmp_remove_list.append(tree_copy[m, :])
            
            remove_array = np.array(tmp_remove_list) if tmp_remove_list else np.array([]).reshape(0, 6)

            if remove_array.size == 0:
                remove_array = local_path[0:1, :]
                tree_copy = self.remove_node(tree_copy, remove_array)
                tree_copy[:, 2] = tree_copy[:, 2] - local_path[1, 2]
                tree_copy[np.where(tree_copy[:, 4] == local_path[1, 4]), 2] = 1e-5
                remove_done = True
                
            else:
                tree_copy = self.remove_node(tree_copy, remove_array)
     
        return tree_copy
    
    def collision_trim(self, tree, localmap, state):
        """Remove collision nodes from tree."""
        tree_copy = tree
        remove_done = False
        remove_list = []
        
        map_w = localmap.info.width
        map_h = localmap.info.height
        origin_x = localmap.info.origin.position.x
        origin_y = localmap.info.origin.position.y
        resolution = localmap.info.resolution
        map_data = np.array(localmap.data)
        
        obs_idx = np.where(map_data == 100)[0]
        
        grid_y = obs_idx // map_w
        grid_x = obs_idx % map_w
        
        local_x = grid_x * resolution + origin_x
        local_y = grid_y * resolution + origin_y
        
        for i in range(len(tree_copy)):
            node = self.global_to_local(tree_copy[i, 0], tree_copy[i, 1], state)
            
            distance = np.sqrt((local_x - node[0]) ** 2 + (local_y - node[1]) ** 2)
            within_obs = distance <= self.param["d_collision"]
            within_dist = distance[within_obs]
            
            potential_energy = np.array([(d**2)/np.exp(d) for d in within_dist])
            potential_energy = np.sum(potential_energy, axis=0)
            
            if potential_energy >= self.param["min_energy"]:
                remove_list.append(tree_copy[i, :])
        
        remove_array = np.array(remove_list) if remove_list else np.array([]).reshape(0, 6)
        tree_copy = self.remove_node(tree_copy, remove_array)

        while remove_done == False:
            tmp_remove_list = []
            
            for l in range(len(remove_array)):
                for m in range(len(tree_copy)):
                    if remove_array[l, 4] == tree_copy[m, 5]:
                        tmp_remove_list.append(tree_copy[m, :])
            
            remove_array = np.array(tmp_remove_list) if tmp_remove_list else np.array([]).reshape(0, 6)

            if remove_array.size == 0:
                remove_done = True
                
            else:
                tree_copy = self.remove_node(tree_copy, remove_array)    
                
        return tree_copy      
    
    def remove_node(self, tree, remove_array):
        """Remove nodes from tree."""
        tree_copy = tree
        for i in range(len(remove_array)):
            tree_copy = np.delete(tree_copy, np.where(tree_copy[:, 4] == remove_array[i, 4]), axis=0)
            
        return tree_copy
    
#%% Generate Local Path Functions
    def apf_local_path(self, tree, global_path, localmap, state):
        """Generate APF local path."""
        tree_copy = tree
        best_cost = 999
        
        parents = tree_copy[:, 5]
        nodes = tree_copy[:, 4]
        
        end_idxs = np.where(~np.isin(nodes, parents))[0]
        
        for i in range(len(end_idxs)):
            l_c = 0
            a_c = 0
            o_c = 0
            path_list = [tree_copy[end_idxs[i], :]]
            node_idx = end_idxs[i]
            parent_idx = np.where(tree_copy[:, 4] == tree_copy[node_idx, 5])[0][0]

            l_c = 1. / tree_copy[node_idx, 2]
            a_c += self.cost_angle(tree_copy, node_idx, parent_idx, global_path)
            o_c = self.cost_obstacle(tree_copy, node_idx, parent_idx, localmap, state)

            for j in range(len(tree_copy)):
                node_idx = parent_idx
                path_list.append(tree_copy[node_idx, :])
                if np.any(tree_copy[:, 4] == tree_copy[node_idx, 5]) == False:
                    break
                else:
                    parent_idx = np.where(tree_copy[:, 4] == tree_copy[node_idx, 5])[0][0]
                    a_c += self.cost_angle(tree_copy, node_idx, parent_idx, global_path)
                    o_c += self.cost_obstacle(tree_copy, node_idx, parent_idx, localmap, state)
                    
            path = np.array(path_list)
            total_cost = self.param["w_l"] * l_c + self.param["w_a"] * (a_c / len(path)) + self.param["w_o"] * o_c
            
            if total_cost < best_cost:
                best_cost = total_cost
                best_idx = end_idxs[i]
                opt_path = np.flip(path, axis=0)
                      
        return opt_path
    
    def cost_angle(self, tree, node_idx, parent_idx, global_path):
        """Calculate angle cost for path."""
        w_d_idx = int(tree[node_idx, 3])

        # Original angle-based cost (kept for reference):
        q_des = np.array([global_path[w_d_idx].pose.position.x, global_path[w_d_idx].pose.position.y])
        q_node = tree[node_idx, 0:2]
        q_parent = tree[parent_idx, 0:2]
        v1 = q_node - q_parent
        v2 = q_des - q_parent
        vector_dot = np.dot(v1, v2)
        norm_v1 = np.linalg.norm(v1)
        norm_v2 = np.linalg.norm(v2)
        if norm_v2 == 0:
            norm_v2 = 1e-5      ## 계산 오류 방지를 위한 최솟값
        ang_error = vector_dot/(norm_v1*norm_v2)
        ang_error = np.arccos(np.clip(ang_error, -1.0, 1.0))
        
        return ang_error
        
    def cost_obstacle(self, tree, node_idx, parent_idx, localmap, state):
        """Calculate obstacle cost for path."""
        d = self.param["veh_dist"]
        q_cur = np.array([state.pose.pose.position.x, state.pose.pose.position.y,
                          0.0])
        
        map_w = localmap.info.width; map_h = localmap.info.height
        map_x = localmap.info.origin.position.x; map_y = localmap.info.origin.position.y 
        resolution = localmap.info.resolution
        map_data = localmap.data
        
        node_coord = tree[node_idx, 0:2]
        parent_coord = tree[parent_idx, 0:2]

        left_x = node_coord[0] - (d * (node_coord[1] - parent_coord[1]))/(np.sqrt((node_coord[1] - parent_coord[1])**2 + (node_coord[0] - parent_coord[0])**2))
        left_y = node_coord[1] + (d * (node_coord[0] - parent_coord[0]))/(np.sqrt((node_coord[1] - parent_coord[1])**2 + (node_coord[0] - parent_coord[0])**2))
        
        right_x = node_coord[0] + (d * (node_coord[1] - parent_coord[1]))/(np.sqrt((node_coord[1] - parent_coord[1])**2 + (node_coord[0] - parent_coord[0])**2))
        right_y = node_coord[1] - (d * (node_coord[0] - parent_coord[0]))/(np.sqrt((node_coord[1] - parent_coord[1])**2 + (node_coord[0] - parent_coord[0])**2))
        
        local_node_x, local_node_y = self.global_to_local(node_coord[0], node_coord[1], q_cur)
        local_left_x, local_left_y = self.global_to_local(left_x, left_y, q_cur)
        local_right_x, local_right_y = self.global_to_local(right_x, right_y, q_cur)
        
        grid_node_x = (local_node_x - map_x) / resolution
        grid_node_y = (local_node_y - map_y) / resolution
        grid_left_x = (local_left_x - map_x) / resolution
        grid_left_y = (local_left_y - map_y) / resolution
        grid_right_x = (local_right_x - map_x) / resolution
        grid_right_y = (local_right_y - map_y) / resolution
        
        grid_node_x = min(max(grid_node_x, 1), map_w - 1)
        grid_node_y = min(max(grid_node_y, 1), map_h - 1)
        grid_left_x = min(max(grid_left_x, 1), map_w - 1)
        grid_left_y = min(max(grid_left_y, 1), map_h - 1)
        grid_right_x = min(max(grid_right_x, 1), map_w - 1)
        grid_right_y = min(max(grid_right_y, 1), map_h - 1)
        
        cost_node = map_data[int((round(grid_node_y) * map_w) + round(grid_node_x))]
        cost_left = map_data[int((round(grid_left_y) * map_w) + round(grid_left_x))]
        cost_right = map_data[int((round(grid_right_y) * map_w) + round(grid_right_x))]
        
        if cost_node == 100 and cost_left == 100 and cost_right == 100:
            obs_cost = 0.4
        else:
            obs_cost = 0
        
        return obs_cost
            
        
#%% Utility Functions
    def steer(self, point1, point2, stepsize):
        """Steer from point1 towards point2."""
        p1 = point1
        p2 = point2
        
        theta = np.arctan2((p2[1] - p1[1]), (p2[0] - p1[0]))
        theta = self.normalize_angle(theta)
        
        p_new_x = p1[0] + np.cos(theta) * stepsize
        p_new_y = p1[1] + np.sin(theta) * stepsize
        
        p_new = np.array([p_new_x, p_new_y])
        
        return p_new
    
    def normalize_angle(self, angle):
        """Normalize angle to [-pi, pi]."""
        result = angle
        
        if np.abs(result) > np.pi:
            if result > 0:
                result = result - 2 * np.pi
            else:
                result = result + 2 * np.pi
                
        return result 
    
    def calculate_perpendicular_distance(self, position, path):
        """Calculate perpendicular distance to path."""
        veh_x = position[0]
        veh_y = position[1]
        
        x_t = path[1][0]
        y_t = path[1][1]
        
        x_t_d = path[0][0]
        y_t_d = path[0][1]
            
        a = x_t - x_t_d
        b = y_t - y_t_d
        c = -x_t*a - y_t*b
        
        ver_dist = abs(a*veh_x + b*veh_y + c) / np.sqrt(a**2 + b**2)
        
        return ver_dist
    
    def calculate_desired_perpendicular_distance(self, position, path, index):
        """Calculate desired perpendicular distance."""
        if index == 0:
            x_t = path[index].pose.position.x
            y_t = path[index].pose.position.y
            
            x_t_d = path[-1].pose.position.x
            y_t_d = path[-1].pose.position.y
            
        else:
            x_t = path[index].pose.position.x
            y_t = path[index].pose.position.y
            
            x_t_d = path[index-1].pose.position.x
            y_t_d = path[index-1].pose.position.y
            
        a = x_t - x_t_d
        b = y_t - y_t_d
        c = -x_t_d * a - y_t_d * b
        
        ver_dist = abs(a * position[0] + b * position[1] + c) / np.sqrt(a**2 + b**2)
        
        return ver_dist
    
    def calculate_attractive_perpendicular_distance(self, position, path, index):
        """Calculate attractive perpendicular distance."""
        if index == 0:
            x_t = path[index].pose.position.x
            y_t = path[index].pose.position.y
            
            x_t_d = path[-1].pose.position.x
            y_t_d = path[-1].pose.position.y
            
        else:
            _x_t = path[index].pose.position.x
            _y_t = path[index].pose.position.y
            
            _x_t_d = path[index-1].pose.position.x
            _y_t_d = path[index-1].pose.position.y
            
        _a = _y_t - _y_t_d
        _b = _x_t_d - _x_t
        _c = _x_t * _y_t_d - _x_t_d * _y_t
        
        _ver_dist = abs(_a*position[0]+_b*position[1]+_c) / np.sqrt(_a**2 + _b**2)
        
        return _ver_dist
    
    def local_to_global(self, point, position, angle):
        """Convert local coordinates to global."""
        rotation_matrix = np.array([[np.cos(angle), -np.sin(angle)],
                                    [np.sin(angle), np.cos(angle)]])
        
        global_coord = np.dot(rotation_matrix, point) + position
        
        return global_coord
    
    def global_to_local(self, x, y, state):
        """Convert global coordinates to local."""
        delta_x = x - state[0]
        delta_y = y - state[1]
        
        rotation = np.array([[np.cos(state[2]), np.sin(state[2])],
                             [-np.sin(state[2]), np.cos(state[2])]])
        
        xy = np.array([delta_x, delta_y])
        xy = np.dot(rotation, xy)
        
        local_x = xy[0]
        local_y = xy[1]
        
        return local_x, local_y 
    
#%% Publish Functions
    def publish_local_path(self, data):
        """Publish local path message."""
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = rp.Time.now()
        for i in range(len(data)):
            pose = PoseStamped()
            pose.pose.position.x = data[i][0]
            pose.pose.position.y = data[i][1]
            msg.poses.append(pose)

        self.pub_local_path_.publish(msg)   
        
    def publish_tree(self, data):
        """Publish tree structure as markers."""
        markerarray = MarkerArray()

        for i in range(len(data)):
            parent_index = data[i][5]

            if np.any(data[:, 4] == parent_index) == True:
                marker = Marker()
                marker.header.frame_id = "map"
                marker.header.stamp = rp.Time.now()
                marker.id = len(data) + i
                marker.type = Marker.LINE_STRIP
                marker.action = Marker.ADD
                marker.scale.x = 0.02
                marker.color = ColorRGBA(0.0, 1.0, 0.0, 1.0)

                start = Point()
                start.x = data[i][0]
                start.y = data[i][1]
                start.z = 0

                node_index = np.where(data[:, 4] == parent_index)[0][0]
                end = Point()
                end.x = data[node_index, 0]
                end.y = data[node_index, 1]
                end.z = 0

                marker.points.append(start)
                marker.points.append(end)

                markerarray.markers.append(marker)

        self.pub_tree_.publish(markerarray)
        