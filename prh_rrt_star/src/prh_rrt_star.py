#!/usr/bin/env python3

import time
import rospy as rp
import numpy as np

from std_msgs.msg import Bool
from nav_msgs.msg import Odometry, Path, OccupancyGrid

from h_prh_rrt_star import CPRHRRTStar

#%% ROS Initialization
class PRHRRTStar(CPRHRRTStar):
    """PRH-RRT* path planning algorithm."""

    def __init__(self):
        super(PRHRRTStar, self).__init__()
        self.init_variables()
        self.init_pubsub()
        # rp.on_shutdown(self._write_logs)
        self.main()

    def build_initial_tree(self, state: Odometry, global_path: Path,
                           localmap: OccupancyGrid, waypoint_index):
        """Build initial tree."""
        q_cur = np.array([state.pose.pose.position.x, state.pose.pose.position.y, self.get_yaw_from_odometry()])
        waypoint = np.array([global_path.poses[waypoint_index].pose.position.x,
                             global_path.poses[waypoint_index].pose.position.y])
        
        q_mean = self.steer(q_cur[0:2], waypoint, self.param["gaussian_mean_dist"])
        
        tree = np.array([[q_cur[0], q_cur[1], 1e-5, 0, 0, -1]])
        tree_count = 0

        while tree_count != self.param["init_tree_num"]:
            q_rand = np.array([
                float(np.random.normal(loc=q_mean[0], scale=self.param["sigma"], size=1)),
                float(np.random.normal(loc=q_mean[1], scale=self.param["sigma"], size=1))
            ])

            q_nearest = self.nearest(tree, q_rand)
            q_apf = self.generate_apf_node(q_cur, q_nearest, q_rand,
                                           localmap, global_path.poses,
                                           waypoint_index, tree_count)
            if self.collision_check(q_nearest, q_apf, q_cur, localmap):
                tree_count += 1
                q_nears = self.find_near_nodes(tree, q_apf, q_cur, localmap)
                best_cost, best_parent_index = self.find_best_parent(q_nears, q_apf)

                q_apf[2] = best_cost
                q_apf[5] = best_parent_index
                tree = np.append(tree, [q_apf], axis=0)
                tree = self.rewire(tree, q_nears, q_apf)

        local_path = self.apf_local_path(tree, global_path.poses, localmap, state)
        return tree, tree_count, local_path

    def prh_rrt_star(self, tree, local_path, state: Odometry,
                     global_path: Path, localmap: OccupancyGrid, tree_count,
                     waypoint_index):
        """Execute one iteration of PRH-RRT* algorithm."""
        q_cur = np.array([state.pose.pose.position.x, state.pose.pose.position.y, self.get_yaw_from_odometry()])
        q_mean = self.calculate_gaussian_mean(local_path)
        q_rand = np.array([
            float(np.random.normal(loc=q_mean[0], scale=self.param["sigma"], size=1)),
            float(np.random.normal(loc=q_mean[1], scale=self.param["sigma"], size=1))
        ])

        q_nearest = self.nearest(tree, q_rand)
        q_apf = self.generate_apf_node(q_cur, q_nearest, q_rand, localmap,
                                       global_path.poses, waypoint_index, tree_count)

        if self.collision_check(q_nearest, q_apf, q_cur, localmap):
            tree_count += 1
            q_nears = self.find_near_nodes(tree, q_apf, q_cur, localmap)
            best_cost, best_parent_index = self.find_best_parent(q_nears, q_apf)

            q_apf[2] = best_cost
            q_apf[5] = best_parent_index
            tree = np.append(tree, [q_apf], axis=0)
            tree = self.rewire(tree, q_nears, q_apf)

        if self.calculate_perpendicular_distance(q_cur, local_path) < self.param["remove_dist_thr"]:
            tree = self.horizon_trim(tree, local_path)

        tree = self.collision_trim(tree, localmap, q_cur)
        return tree, tree_count

    def main(self):
        """Main ROS loop for path planning."""
        rate = rp.Rate(30)
        local_path = None

        while not rp.is_shutdown():
            cycle_start = time.time()

            if self.has_state and self.has_gpp and self.has_map and self.has_index:
                if len(self.tree) >= self.param["N_p"]:
                    self.tree, self.tree_count = self.prh_rrt_star(
                        self.tree, local_path, self.odom,
                        self.global_path, self.localmap,
                        self.tree_count, self.waypoint_index)
                    local_path = self.apf_local_path(
                        self.tree, self.global_path.poses,
                        self.localmap, self.odom)
                    self.publish_local_path(local_path)
                    self.publish_tree(self.tree)
                    self.is_stopped = False
                    self.pub_stop_flag_.publish(Bool(data=self.is_stopped))
                else:
                    self.is_stopped = True
                    self.pub_stop_flag_.publish(Bool(data=self.is_stopped))
                    print(self.is_stopped)
                    self.tree, self.tree_count, local_path = \
                        self.build_initial_tree(self.odom, self.global_path,
                                                self.localmap, self.waypoint_index)
                try:
                    self.cycle_times.append(time.time() - cycle_start)
                except Exception:
                    pass

            rate.sleep()

        try:
            self._write_logs()
        except Exception as e:
            rp.logwarn(f"Failed to write cycle time logs on exit: {e}")


if __name__ == '__main__':
    try:
        rp.init_node('PRH_RRT', anonymous=False)
        runner = PRHRRTStar()
        rp.spin()
    except rp.ROSInternalException:
        pass
        
        
