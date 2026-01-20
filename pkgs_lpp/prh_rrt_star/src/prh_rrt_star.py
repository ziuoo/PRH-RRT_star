#!/usr/bin/env python3

import os
import time
import statistics
import rospy as rp
import numpy as np

from nav_msgs.msg import Odometry, Path, OccupancyGrid

from h_prh_rrt_star import CPRHRRTStar

#%% ROS Initialization
class PRHRRTStar(CPRHRRTStar):
    """PRH-RRT* path planning algorithm."""

    def __init__(self):
        super(PRHRRTStar, self).__init__()
        self.init_variables()
        self.cycle_times = []
        self._logs_written = False
        self.init_pubsub()
        rp.on_shutdown(self._write_logs)
        self.main()

    def build_initial_tree(self, state: Odometry, global_path: Path,
                           localmap: OccupancyGrid, waypoint_index):
        """Build initial tree."""
        p_cur = np.array([state.pose.pose.position.x, state.pose.pose.position.y, 0.0])
        waypoint = global_path.poses[waypoint_index].pose.position
        waypoint_pos = np.array([waypoint.x, waypoint.y])
        
        p_mean = self.steer(p_cur[0:2], waypoint_pos, self.param["gaussian_mean_dist"])
        
        tree_nodes = [[p_cur[0], p_cur[1], 1e-5, 0, 0, -1]]
        tree_count = 0

        while tree_count != self.param["init_tree_num"]:
            p_rand = np.array([
                float(np.random.normal(loc=p_mean[0], scale=self.param["sigma"], size=1)),
                float(np.random.normal(loc=p_mean[1], scale=self.param["sigma"], size=1))
            ])

            tree = np.array(tree_nodes)
            p_nearest = self.nearest(tree, p_rand)
            p_apf = self.generate_apf_node(p_cur, p_nearest, p_rand,
                                           localmap, global_path.poses,
                                           waypoint_index, tree_count)
            if self.collision_check(p_nearest, p_apf, p_cur, localmap):
                tree_count += 1
                p_nears = self.find_near_nodes(tree, p_apf, p_cur, localmap)
                best_cost, best_parent_index = self.find_best_parent(p_nears, p_apf)

                p_apf[2] = best_cost
                p_apf[5] = best_parent_index
                tree = np.append(tree, [p_apf], axis=0)
                tree = self.rewire(tree, p_nears, p_apf)

        local_path = self.apf_local_path(tree, global_path.poses, localmap, state)
        return tree, tree_count, local_path

    def prh_rrt_star(self, tree, local_path, state: Odometry,
                     global_path: Path, localmap: OccupancyGrid, tree_count,
                     waypoint_index):
        """Execute one iteration of PRH-RRT* algorithm."""
        p_cur = np.array([state.pose.pose.position.x, state.pose.pose.position.y, 0.0])
        p_mean = self.calculate_gaussian_mean(local_path)
        p_rand = np.array([
            float(np.random.normal(loc=p_mean[0], scale=self.param["sigma"], size=1)),
            float(np.random.normal(loc=p_mean[1], scale=self.param["sigma"], size=1))
        ])

        p_nearest = self.nearest(tree, p_rand)
        p_apf = self.generate_apf_node(p_cur, p_nearest, p_rand, localmap,
                                       global_path.poses, waypoint_index, tree_count)

        if self.collision_check(p_nearest, p_apf, p_cur, localmap):
            tree_count += 1
            p_nears = self.find_near_nodes(tree, p_apf, p_cur, localmap)
            best_cost, best_parent_index = self.find_best_parent(p_nears, p_apf)

            p_apf[2] = best_cost
            p_apf[5] = best_parent_index
            tree = np.append(tree, [p_apf], axis=0)
            tree = self.rewire(tree, p_nears, p_apf)

        if self.calculate_perpendicular_distance(p_cur, local_path) < self.param["remove_dist_thr"]:
            tree = self.horizon_trim(tree, local_path)

        tree = self.collision_trim(tree, localmap, p_cur)
        return tree, tree_count

    def main(self):
        """Main ROS loop for path planning."""
        rate = rp.Rate(30)
        local_path = None

        while not rp.is_shutdown():
            cycle_start = time.time()

            if self.has_state and self.has_gpp and self.has_map and self.has_index:
                if self.tree_count == 0:
                    self.tree, self.tree_count, local_path = \
                        self.build_initial_tree(self.odom, self.global_path,
                                               self.localmap, self.waypoint_index)
                else:
                    self.tree, self.tree_count = self.prh_rrt_star(
                        self.tree, local_path, self.odom, self.global_path,
                        self.localmap, self.tree_count, self.waypoint_index)
                    if len(self.tree) >= self.param["N_p"]:
                        self.has_lpp = True
                        self.srv_stop_flag_(self.has_lpp)
                        local_path = self.apf_local_path(
                            self.tree, self.global_path.poses,
                            self.localmap, self.odom)
                        self.publish_local_path(local_path)
                        self.publish_tree(self.tree)
                    else:
                        self.has_lpp = False
                        self.srv_stop_flag_(self.has_lpp)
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


if __name__ == '__main__':
    try:
        rp.init_node('PRH_RRT', anonymous=False)
        runner = PRHRRTStar()
        rp.spin()
    except rp.ROSInternalException:
        pass
        
        
