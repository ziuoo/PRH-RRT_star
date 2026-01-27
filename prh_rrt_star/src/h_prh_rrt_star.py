#!/usr/bin/env python3

import os
import yaml
import time
import statistics
import rospy as rp
import numpy as np

from std_msgs.msg import Bool, ColorRGBA
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Odometry, Path, OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray
from tf.transformations import euler_from_quaternion

#%% ROS Initialization
class CPRHRRTStar:
    """PRH-RRT* base class for path planning."""

#%% ROS Initialization
    def __init__(self):
        pass

    def init_variables(self):
        """Initialize ROS parameters and variables."""
        self.global_path = Path()
        self.odom = Odometry()
        self.localmap = OccupancyGrid()

        self.has_map = False
        self.has_gpp = False
        self.has_state = False
        self.has_index = False
        self.is_stopped = False

        self.tree_count = 0
        self.waypoint_index = 0
        self.tree = np.array([np.zeros(6)])

        self.cycle_times = []
        self._logs_written = False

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
        self.pub_stop_flag_ = rp.Publisher('/rover/stop_flag', Bool, queue_size=1)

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
        distances = np.linalg.norm(q_apf[0:2] - tree[:, 0:2], axis=1)
        
        # 거리 조건으로 후보 노드 필터링
        mask = (distances > 0.01) & (distances <= self.param["radius"])
        candidate_indices = np.where(mask)[0]
        
        q_nears = []
        for idx in candidate_indices:
            if self.collision_check(tree[idx, 0:2], q_apf, q_cur, localmap):
                q_nears.append(tree[idx, :])

        return np.array(q_nears) if q_nears else np.array([]).reshape(0, 6)
    
    def find_best_parent(self, q_nears, q_apf):
        """Find best parent node minimizing path length."""
        if len(q_nears) == 0:
            return q_apf[2], q_apf[5]
        
        distances = np.linalg.norm(q_nears[:, 0:2] - q_apf[0:2], axis=1)
        costs = distances + q_nears[:, 2]
        
        # 최소 비용 노드 찾기
        min_idx = np.argmin(costs)
        best_cost = costs[min_idx]
        best_parent_index = q_nears[min_idx, 4]
        
        # q_apf의 초기 비용과 비교하여 더 좋은 값 선택
        if q_apf[2] < best_cost:
            best_cost = q_apf[2]
            best_parent_index = q_apf[5]
        
        return best_cost, best_parent_index
    
    def rewire(self, tree, q_nears, q_bias):
        """Rewire tree to optimize path lengths."""
        if len(q_nears) == 0:
            return tree
        
        result_tree = tree.copy()
        
        distances = np.linalg.norm(q_nears[:, 0:2] - q_bias[0:2], axis=1)
        costs = distances + q_bias[2]
        
        # 개선된 노드 필터링
        improved_mask = costs < q_nears[:, 2]
        
        if not np.any(improved_mask):
            return result_tree
        
        # 개선된 노드만 업데이트
        for idx in np.where(improved_mask)[0]:
            node_id = q_nears[idx, 4]
            tree_mask = result_tree[:, 4] == node_id
            result_tree[tree_mask, 2] = costs[idx]
            result_tree[tree_mask, 5] = q_bias[4]
        
        return result_tree
    
#%% Generate APF Node Functions
    def generate_apf_node(self, q_cur, q_nearest, q_rand, localmap,
                          global_path, waypoint_index, tree_count):
        """Generate APF-based node with attractive and repulsive forces."""
        w_d_idx = self.find_desired_waypoint(q_nearest, global_path, waypoint_index)
        w_d = np.array([global_path[w_d_idx].pose.position.x,
                        global_path[w_d_idx].pose.position.y])
        
        # 거리 기반 계산
        goal_dist = np.linalg.norm(q_nearest[0:2] - w_d)
        rand_dist = np.linalg.norm(q_nearest[0:2] - q_rand)
        
        # 힘 계산
        f_att = self.param["xi"] * (w_d - q_nearest[0:2]) / goal_dist
        f_obs, u_obs = self.calculate_total_obstacle_force(q_cur, q_nearest, localmap)
        
        # 반발력 계산
        if np.any(f_obs):  # np.all(f_obs == 0) 대신 np.any 사용
            f_rep = self.param["eta"] * f_obs / np.linalg.norm(f_obs, 2)
        else:
            f_rep = np.array([0.0, 0.0])
        
        f_rand = self.param["delta"] * (q_rand - q_nearest[0:2]) / rand_dist
        
        # 총 힘 계산 (조건부 단순화)
        d_att = self.calculate_attractive_perpendicular_distance(q_nearest, global_path, w_d_idx)
        if d_att <= self.param["att_thr"] and u_obs == 0.0:
            f_total = f_att
        else:
            f_total = f_att + f_rand - f_rep
        
        # 좌표 및 경로 길이 계산
        f_total_norm = np.linalg.norm(f_total, 2)
        coord = q_nearest[0:2] + self.param["epsilon"] * f_total / f_total_norm
        path_len = np.linalg.norm(q_nearest[0:2] - coord) + q_nearest[2]
        
        # 최종 노드 배열 생성
        return np.array([coord[0], coord[1], path_len, w_d_idx,
                        tree_count + 1, q_nearest[4]])
    
    def calculate_total_obstacle_force(self, q_cur, q_nearest, localmap):
        """Calculate total repulsive force from obstacles."""
        map_w = localmap.info.width
        origin_x = localmap.info.origin.position.x
        origin_y = localmap.info.origin.position.y
        resolution = localmap.info.resolution
        map_data = np.array(localmap.data)

        q_nearest_local = self.global_to_local(q_nearest[0], q_nearest[1], q_cur)

        obs_idx = np.where(map_data == 100)[0]
        
        if len(obs_idx) == 0:
            return np.array([0.0, 0.0]), 0.0

        grid_y = obs_idx // map_w
        grid_x = obs_idx % map_w

        local_x = grid_x * resolution + origin_x
        local_y = grid_y * resolution + origin_y

        # 벡터화된 거리 계산
        distances = np.sqrt((local_x - q_nearest_local[0]) ** 2 +
                            (local_y - q_nearest_local[1]) ** 2)

        d_obs = self.param["d_obs"]
        d_obs_extended = d_obs + 0.4
        
        # Force 계산 (거리 <= d_obs)
        within_obs = distances <= d_obs
        if np.any(within_obs):
            d_vals = distances[within_obs]
            x_vals = local_x[within_obs]
            y_vals = local_y[within_obs]
            
            # 벡터화된 계산: (1/d_obs - 1/d) * (1/d^2) * (q_nearest_local - [x, y])
            coeff = (1/d_obs - 1/d_vals) * (1/(d_vals**2))
            direction = q_nearest_local[:2] - np.column_stack([x_vals, y_vals])
            f_obs = np.sum(coeff[:, np.newaxis] * direction, axis=0)
        else:
            f_obs = np.array([0.0, 0.0])
        
        # Energy 계산 (거리 <= d_obs + 0.4)
        within_energy = distances <= d_obs_extended
        if np.any(within_energy):
            e_vals = distances[within_energy]
            u_obs = np.sum((e_vals**2) / np.exp(e_vals))
        else:
            u_obs = 0.0

        return f_obs, u_obs
    
    def calculate_gaussian_mean(self, local_path):
        """Calculate Gaussian distribution mean from local path."""
        # 연속된 포인트 간의 거리 벡터화 계산
        distances = np.linalg.norm(np.diff(local_path[:, 0:2], axis=0), axis=1)
        
        # 누적 거리 계산
        cumsum_dist = np.concatenate([[0], np.cumsum(distances)])
        
        # 임계값을 초과하는 첫 번째 인덱스 찾기
        gaussian_mean_dist = self.param["gaussian_mean_dist"]
        idx = np.searchsorted(cumsum_dist, gaussian_mean_dist, side='right') - 1
        idx = min(max(idx, 0), len(local_path) - 1)
        
        return local_path[idx, 0:2]
    
    def find_desired_waypoint(self, p_nearest, global_path, waypoint_index):
        """Find desired waypoint for APF biasing."""
        # 범위 결정
        gpp_range = min(waypoint_index + self.param["wp_range"], len(global_path) - 1)
        
        # 범위 내 모든 waypoint 좌표 벡터화 추출
        waypoints = np.array([[global_path[i].pose.position.x, 
                              global_path[i].pose.position.y]
                             for i in range(waypoint_index, gpp_range + 1)])
        
        # 벡터화된 거리 계산
        distances = np.linalg.norm(waypoints - p_nearest[0:2], axis=1)
        
        # 최소 거리 인덱스와 최적 waypoint 찾기
        min_idx = np.argmin(distances)
        w_k_idx = waypoint_index + min_idx
        w_k = waypoints[min_idx]
        
        # 수직 거리 계산
        d_w = self.calculate_desired_perpendicular_distance(w_k, global_path, w_k_idx)
        d_n = self.calculate_desired_perpendicular_distance(p_nearest, global_path, w_k_idx)
        err_dist = d_n - d_w
        
        # 최종 waypoint 결정
        if err_dist >= -0.3:
            w_d_idx = min(w_k_idx + 1, len(global_path) - 1)
        else:
            w_d_idx = w_k_idx
        
        return w_d_idx
    
#%% Collision Check Function
    def collision_check(self, point1, point2, state, localmap):
        """Check collision between two points using occupancy grid."""
        map_w = localmap.info.width
        map_h = localmap.info.height
        origin_x = localmap.info.origin.position.x
        origin_y = localmap.info.origin.position.y
        resolution = localmap.info.resolution
        map_data = localmap.data
        
        # 경로 각도 계산
        theta = np.arctan2((point2[1] - point1[1]), (point2[0] - point1[0]))
        theta = self.normalize_angle(theta)
        end_dist = np.linalg.norm(point1[0:2] - point2[0:2])
        
        # 종점 지점 미리 계산 (루프 밖으로)
        local_end_x, local_end_y = self.global_to_local(point2[0], point2[1], state)
        grid_end_x = int(np.clip((local_end_x - origin_x) / resolution, 1, map_w - 1))
        grid_end_y = int(np.clip((local_end_y - origin_y) / resolution, 1, map_h - 1))
        
        if map_data[grid_end_y * map_w + grid_end_x] == 100:
            return False
        
        # 경로 상의 포인트들 확인
        for step in np.arange(0, end_dist, self.param["obs_checksize"]):
            check_x = point1[0] + np.cos(theta) * step
            check_y = point1[1] + np.sin(theta) * step
            
            local_x, local_y = self.global_to_local(check_x, check_y, state)
            
            grid_x = int(np.clip((local_x - origin_x) / resolution, 1, map_w - 1))
            grid_y = int(np.clip((local_y - origin_y) / resolution, 1, map_h - 1))
            
            if map_data[grid_y * map_w + grid_x] == 100:
                return False
        
        return True
    
#%% Tree Trim Functions
    def horizon_trim(self, tree, local_path):
        """Remove nodes outside horizon from tree."""
        tree_copy = tree.copy()
        
        # 초기 제거 리스트: local_path[0]의 부모인 노드들 찾기
        remove_list = [local_path[0, :]]
        local_path_ids = local_path[:, 4]
        
        # 벡터화된 방식으로 부모 찾기
        parent_mask = np.isin(tree_copy[:, 5], [local_path[0, 4]])
        remove_list.extend(tree_copy[parent_mask])
        
        # local_path에 포함된 모든 node_id 제거
        remove_list = [node for node in remove_list if node[4] not in local_path_ids]
        
        remove_array = np.array(remove_list) if remove_list else np.array([]).reshape(0, 6)
        tree_copy = self.remove_node(tree_copy, remove_array)
        
        # 반복적으로 연결된 노드 제거
        while len(remove_array) > 0:
            # 제거된 노드들의 자식 찾기
            parent_ids = remove_array[:, 4]
            child_mask = np.isin(tree_copy[:, 5], parent_ids)
            
            if not np.any(child_mask):
                # 더 이상 제거할 자식이 없으면 종료
                remove_array = local_path[0:1, :]
                tree_copy = self.remove_node(tree_copy, remove_array)
                tree_copy[:, 2] = tree_copy[:, 2] - local_path[1, 2]
                tree_copy[np.where(tree_copy[:, 4] == local_path[1, 4]), 2] = 1e-5
                break
            
            remove_array = tree_copy[child_mask]
            tree_copy = self.remove_node(tree_copy, remove_array)
     
        return tree_copy
    
    def collision_trim(self, tree, localmap, state):
        ## 변수 초기화
        _tree = tree
        _remove_done = False
        _remove_array = np.array([np.zeros(6)])
        _tmp_remove_array = np.array([np.zeros(6)])
        
        
        map_w = localmap.info.width
        map_h = localmap.info.height
        origin_x = localmap.info.origin.position.x
        origin_y = localmap.info.origin.position.y
        resolution = localmap.info.resolution
        map_data = np.array(localmap.data)
        
        ## localmap 에서 장애물에 해당하는 grid index 추출
        obs_idx = np.where(map_data == 100)[0]
        
        ## grid2local 좌표 변환
        grid_y = obs_idx // map_w
        grid_x = obs_idx % map_w
        
        local_x = grid_x * resolution + origin_x
        local_y = grid_y * resolution + origin_y
        
        ## 모든 트리노드에 대해 충돌 가능성 검사
        for i in range(len(tree)):
            potential_energy = 0
            node = self.global_to_local(_tree[i, 0], _tree[i, 1], state)
            
            distance = np.sqrt((local_x - node[0]) ** 2 + (local_y - node[1]) ** 2)
            within_obs = distance <= self.param["d_collision"]
            within_dist = distance[within_obs]
            
            potential_energy = np.array([(d**2)/np.exp(d) for d in within_dist])
            potential_energy = np.sum(potential_energy, axis=0)
            
            ## 충돌한다면 remove array에 저장
            if potential_energy >= self.param["min_energy"]:
                _tmp_remove_array = np.append(_tmp_remove_array, [_tree[i, :]], axis=0)
            
        _tmp_remove_array = np.delete(_tmp_remove_array, 0, axis=0)
        _remove_array = _tmp_remove_array
        
        _tree = self.remove_node(_tree, _remove_array)

        ## 충돌 노드와 연결된 모든 자식노드 삭제
        while _remove_done == False:
            _tmp_remove_array = np.array([np.zeros(6)])
            
            for l in range(len(_remove_array)):
                for m in range(len(_tree)):
                    if _remove_array[l, 4] == _tree[m, 5]:
                        _tmp_remove_array = np.append(_tmp_remove_array, [_tree[m, :]], axis=0)
            
            _tmp_remove_array = np.delete(_tmp_remove_array, 0, axis=0)
            _remove_array = _tmp_remove_array

            if _remove_array.size == 0:
                _remove_done = True
                
            else:
                _tree = self.remove_node(_tree, _remove_array)    
                
        return _tree   
    
    # def collision_trim(self, tree, localmap, state):
    #     """Remove collision nodes from tree."""
    #     map_w = localmap.info.width
    #     origin_x = localmap.info.origin.position.x
    #     origin_y = localmap.info.origin.position.y
    #     resolution = localmap.info.resolution
    #     map_data = np.array(localmap.data)
        
    #     obs_idx = np.where(map_data == 100)[0]
        
    #     if len(obs_idx) == 0:
    #         return tree
        
    #     grid_y = obs_idx // map_w
    #     grid_x = obs_idx % map_w
        
    #     local_x = grid_x * resolution + origin_x
    #     local_y = grid_y * resolution + origin_y
        
    #     # 충돌 노드를 boolean mask로 식별
    #     tree_copy = tree.copy()
    #     remove_mask = np.zeros(len(tree_copy), dtype=bool)
    #     d_collision = self.param["d_collision"]
    #     min_energy = self.param["min_energy"]
        
    #     for i in range(len(tree_copy)):
    #         node = self.global_to_local(tree_copy[i, 0], tree_copy[i, 1], state)
            
    #         distance = np.sqrt((local_x - node[0]) ** 2 + (local_y - node[1]) ** 2)
    #         within_obs = distance <= d_collision
            
    #         if np.any(within_obs):
    #             within_dist = distance[within_obs]
    #             # 벡터화된 에너지 계산
    #             potential_energy = np.sum((within_dist**2) / np.exp(within_dist))
    #             remove_mask[i] = potential_energy >= min_energy
        
    #     # 첫 번째 충돌 노드 제거
    #     remove_array = tree_copy[remove_mask]
    #     tree_copy = self.remove_node(tree_copy, remove_array)
        
    #     # 반복적으로 연결된 노드 제거
    #     while len(remove_array) > 0:
    #         parent_ids = remove_array[:, 4]
    #         child_mask = np.isin(tree_copy[:, 5], parent_ids)
            
    #         if not np.any(child_mask):
    #             break
            
    #         remove_array = tree_copy[child_mask]
    #         tree_copy = self.remove_node(tree_copy, remove_array)
        
    #     return tree_copy      
    
    def remove_node(self, tree, remove_array):
        """Remove nodes from tree."""
        if len(remove_array) == 0:
            return tree
        
        # 제거할 node_id 모두 추출
        remove_ids = remove_array[:, 4]
        
        # 벡터화된 boolean mask로 유지할 노드 선택
        keep_mask = ~np.isin(tree[:, 4], remove_ids)
        
        # 한 번에 필터링
        return tree[keep_mask]
    
#%% Generate Local Path Functions
    def apf_local_path(self, tree, global_path, localmap, state):
        """Generate APF local path."""
        tree_copy = tree
        best_cost = 999
        opt_path = None
        
        parents = tree_copy[:, 5]
        nodes = tree_copy[:, 4]
        
        # node_id를 key로 하는 parent_idx 매핑 미리 생성
        node_to_idx = {tree_copy[i, 4]: i for i in range(len(tree_copy))}
        
        # leaf 노드 찾기
        end_idxs = np.where(~np.isin(nodes, parents))[0]
        
        for end_idx in end_idxs:
            # 경로 역추적
            path_list = []
            node_idx = end_idx
            a_c = 0.0
            o_c = 0.0
            
            while node_idx >= 0:
                path_list.append(tree_copy[node_idx, :])
                
                # 부모 인덱스 찾기
                parent_id = tree_copy[node_idx, 5]
                if parent_id not in node_to_idx:
                    break
                
                parent_idx = node_to_idx[parent_id]
                
                # 마지막 노드가 아니면 비용 계산
                if node_idx != end_idx:
                    a_c += self.cost_angle(tree_copy, node_idx, parent_idx, global_path)
                    o_c += self.cost_obstacle(tree_copy, node_idx, parent_idx, localmap, state)
                
                node_idx = parent_idx
            
            # 첫 번째 edge 비용 계산
            if len(path_list) > 1:
                a_c += self.cost_angle(tree_copy, end_idx, node_to_idx[tree_copy[end_idx, 5]], global_path)
                o_c = self.cost_obstacle(tree_copy, end_idx, node_to_idx[tree_copy[end_idx, 5]], localmap, state)
            
            l_c = 1.0 / tree_copy[end_idx, 2]
            
            path = np.array(path_list)
            total_cost = self.param["w_l"] * l_c + self.param["w_a"] * (a_c / len(path)) + self.param["w_o"] * o_c
            
            if total_cost < best_cost:
                best_cost = total_cost
                opt_path = np.flip(path, axis=0)
                      
        return opt_path
    
    def cost_angle(self, tree, node_idx, parent_idx, global_path):
        """Calculate angle cost for path."""
        w_d_idx = int(tree[node_idx, 3])
        q_des = np.array([global_path[w_d_idx].pose.position.x, global_path[w_d_idx].pose.position.y])
        q_node = tree[node_idx, 0:2]
        q_parent = tree[parent_idx, 0:2]
        
        v1 = q_node - q_parent
        v2 = q_des - q_parent
        
        norm_v1 = np.linalg.norm(v1)
        norm_v2 = np.maximum(np.linalg.norm(v2), 1e-5)
        
        cos_angle = np.dot(v1, v2) / (norm_v1 * norm_v2)
        return np.arccos(np.clip(cos_angle, -1.0, 1.0))
        
    def cost_obstacle(self, tree, node_idx, parent_idx, localmap, state):
        """Calculate obstacle cost for path."""
        d = self.param["veh_dist"]
        q_cur = np.array([state.pose.pose.position.x, state.pose.pose.position.y, 0.0])
        
        map_w = localmap.info.width
        map_h = localmap.info.height
        map_x = localmap.info.origin.position.x
        map_y = localmap.info.origin.position.y
        resolution = localmap.info.resolution
        map_data = localmap.data
        
        node_coord = tree[node_idx, 0:2]
        parent_coord = tree[parent_idx, 0:2]
        
        # 벡터 거리 한 번만 계산
        delta = node_coord - parent_coord
        dist = np.linalg.norm(delta)
        
        # 수직 방향 단위벡터
        perp = np.array([-delta[1], delta[0]]) / dist
        
        # left, right, node 좌표 한 번에 계산
        coords = np.array([
            node_coord + d * perp,  # left
            node_coord - d * perp,  # right
            node_coord              # node
        ])
        
        # 모든 좌표를 로컬로 변환
        local_coords = np.array([self.global_to_local(coords[i, 0], coords[i, 1], q_cur) 
                                for i in range(3)])
        
        # grid 좌표로 변환 및 clipping
        grid_coords = ((local_coords - np.array([map_x, map_y])) / resolution).astype(int)
        grid_coords = np.clip(grid_coords, 1, np.array([map_w - 1, map_h - 1]))
        
        # 세 포인트의 비용 확인
        costs = np.array([map_data[int(grid_coords[i, 1] * map_w + grid_coords[i, 0])] 
                         for i in range(3)])
        
        return 0.4 if np.all(costs == 100) else 0
            
        
#%% Utility Functions
    def steer(self, point1, point2, stepsize):
        """Steer from point1 towards point2."""
        delta = point2 - point1
        theta = self.normalize_angle(np.arctan2(delta[1], delta[0]))
        direction = np.array([np.cos(theta), np.sin(theta)])
        return point1 + stepsize * direction
    
    def normalize_angle(self, angle: float) -> float:
        """Normalize angle to [-π, π] range."""
        while angle > np.pi:
            angle -= 2 * np.pi
        while angle < -np.pi:
            angle += 2 * np.pi
        return angle
     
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
            x_t = path[index].pose.position.x
            y_t = path[index].pose.position.y
            
            x_t_d = path[index-1].pose.position.x
            y_t_d = path[index-1].pose.position.y
            
        a = y_t - y_t_d
        b = x_t_d - x_t
        c = x_t * y_t_d - x_t_d * y_t
        
        ver_dist = abs(a*position[0]+b*position[1]+c) / np.sqrt(a**2 + b**2)
        
        return ver_dist
    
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

    def get_yaw_from_odometry(self) -> float:
        """Extract yaw angle from odometry quaternion and normalize."""
        orientation = self.odom.pose.pose.orientation
        quaternion = [
            orientation.x, orientation.y,
            orientation.z, orientation.w
        ]

        euler_angles = euler_from_quaternion(quaternion)
        yaw = euler_angles[2]
        return self.normalize_angle(yaw) 
    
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
            parent_index = int(data[i][5])

            # parent_index가 -1이 아닌 경우만 엣지 마커 생성
            if parent_index >= 0 and np.any(data[:, 4] == parent_index):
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

#%% Logging
    def _write_logs(self):
        """Write cycle time statistics to CSV log file."""
        if getattr(self, '_logs_written', False):
            return
        
        try:
            avg_cycle_time = statistics.mean(self.cycle_times) if self.cycle_times else 0.0
            base_dir = os.path.dirname(os.path.abspath(__file__))
            logs_dir = os.path.join(base_dir, '..', 'logs')
            os.makedirs(logs_dir, exist_ok=True)

            timestamp = time.strftime("%Y%m%d_%H%M%S", time.localtime())
            csv_path = os.path.join(logs_dir, f'prh_rrt_summary_{timestamp}.csv')
            with open(csv_path, 'w') as f:
                f.write('average_cycle_time_s\n')
                f.write(f"{avg_cycle_time:.6f}\n")
        except Exception as e:
            rp.logwarn(f"Failed to write cycle time logs: {e}")
        finally:
            self._logs_written = True