import time
import numpy as np

from multi_drone import MultiDrone

DEBUG = False   # flag for print the debug information

class TreeNode:
    def __init__(self, value):
        self.parent = None
        self.value = value
        self.children = []

class Tree:
    def __init__(self, root_value):
        self.root = TreeNode(root_value)
        self.nodes = [self.root]

    def add(self, value, parent_node) -> TreeNode:
        new_node = TreeNode(value)
        parent_node.children.append(new_node)   #add children
        new_node.parent = parent_node           #bind the parent
        self.nodes.append(new_node)
        return new_node

def sample_c_space(sim: MultiDrone) -> np.array:
    bounds = sim._bounds            # [[x_min, x_max], [y_min, y_max], [z_min, z_max]]
    lower = bounds[:, 0]
    upper = bounds[:, 1]
    samples = np.random.uniform(lower, upper, size = (sim.N, 3))
    return samples.astype(np.float32)

def nearest_neighbor_node(tree: Tree, sample: np.ndarray) -> TreeNode:
    best_node = tree.root
    best_dist = np.linalg.norm(tree.root.value - sample)

    #skip the root node
    for node in tree.nodes[1:]:
        dist = np.linalg.norm(sample - node.value)
        if dist < best_dist:
            best_node = node
            best_dist = dist
    return best_node

def cut_with_no_collision(sim: MultiDrone, tree_node_config: np.ndarray, sample_config: np.ndarray, dist_limit: float) -> np.ndarray | None:
    """
    include distance less than dist_limit
    and
    no collision
    """
    direction = sample_config - tree_node_config
    distance = float( np.linalg.norm(direction) )
    unit_direction = direction / distance

    target_config = tree_node_config + min(distance, dist_limit) * unit_direction
    #test target first reduce the computation
    if sim.motion_valid(tree_node_config, target_config):
        return target_config


    #if there is collision, need to find shorter that not has collision
    # use binary search to find the segment that is less than dist_limit and collision free
    upper_dist = min(distance, dist_limit)
    lower_dist = 0.0

    least_free = tree_node_config

    while upper_dist - lower_dist > 1e-3:
        mid_dist = (lower_dist + upper_dist) / 2
        mid_config = tree_node_config + mid_dist * direction

        if sim.motion_valid(least_free, mid_config):
            # valid means that from the tree_config to mid_config is all free, no need to check this part again
            least_free = mid_config
            lower_dist = mid_dist
        else:
            # collide
            upper_dist = mid_dist

    if np.linalg.norm(least_free - tree_node_config) > 1e-6:
        return least_free
    else:
        return None

def extract_path(node: TreeNode) -> list[np.ndarray]:
    path = []
    while node is not None:
        path.append(node.value)
        node = node.parent
    return path[::-1]


def bi_rrt(sim: MultiDrone, time_limit: float, dist_limit: float):
    """
    Parameter:
        sim: MultiDrone
        time_limit: float which is the time limit of the sample planning
        dist_limit: float which is the distance limit when expanding the new node
    Return:
        List: the path from initial to goal
        runtime: float which is the time cost of the planning
        sample_count: how many sample points have been sampled
        None: failure
    """
    # extract the configuration
    init_config = sim.initial_configuration
    goal_config = sim.goal_positions.astype(np.float32)

    # init bidirectional tree
    initial_tree = Tree(init_config)
    goal_tree = Tree(goal_config)
    sample_count = 0

    # record the start time
    t_start = time.time()
    while time.time() - t_start < time_limit:
        # ===================================== expand initial tree ===============================
        q_sample = sample_c_space(sim)
        sample_count += 1
        q_init_near_node = nearest_neighbor_node(initial_tree, q_sample)
        q_cut = cut_with_no_collision(sim, q_init_near_node.value, q_sample, dist_limit)

        # q_cut must exist and not too close with the node in the tree (see as duplicated sampling)
        if q_cut is not None and np.linalg.norm(q_cut - q_init_near_node.value) > 1e-6:
            q_cut_node = initial_tree.add(q_cut, q_init_near_node)

            # step 1: check if q_cut in the initial tree reaches the goal
            if sim.is_goal(q_cut):
                if DEBUG: print(f"runtime: {time.time() - t_start:6.4f}   sample_count: {sample_count}  [Extract]: init_tree -> goal")
                return extract_path(q_cut_node), time.time() - t_start, sample_count

            # step 2:  check initial tree can directly connect to goal configuration
            if sim.motion_valid(q_cut, goal_config):
                if DEBUG: print(f"runtime: {time.time() - t_start:6.4f}   sample_count: {sample_count}  [Extract]: sample on initial_tree -> goal")
                return extract_path(q_cut_node) + [goal_config],time.time() - t_start, sample_count

            # step 3: try to connect to goal tree
            q_goal_near_node = nearest_neighbor_node(goal_tree, q_cut)
            # test whether we can validly move from q_cut to nearest node in goal tree
            if sim.motion_valid(q_cut, q_goal_near_node.value):
                if DEBUG: print(f"runtime: {time.time() - t_start:6.4f}   sample_count: {sample_count}  [Extract]: sample on initial_tree -> nearest node on goal_tree")
                return extract_path(q_cut_node) + extract_path(q_goal_near_node)[::-1],time.time() - t_start, sample_count


        # ===================================== expand goal tree =====================================
        q_sample = sample_c_space(sim)
        sample_count += 1
        q_goal_near_node = nearest_neighbor_node(goal_tree, q_sample)
        q_cut = cut_with_no_collision(sim, q_goal_near_node.value, q_sample, dist_limit)

        # q_cut must exist and not too close with the node in the tree (see as duplicated sampling)
        if q_cut is not None and np.linalg.norm(q_cut - q_goal_near_node.value) > 1e-6:
            q_cut_node = goal_tree.add(q_cut, q_goal_near_node)

            # try to connect to initial tree
            q_init_near_node = nearest_neighbor_node(initial_tree, q_cut)
            # test whether we can validly move from q_cut to nearest node in initial tree
            if sim.motion_valid(q_cut, q_init_near_node.value):
                if DEBUG: print(f"runtime: {time.time() - t_start:6.4f}   sample_count: {sample_count}  [Extract]: sample on goal_tree -> nearest node on initial_tree")
                return extract_path(q_init_near_node) + extract_path(q_cut_node)[::-1], time.time() - t_start, sample_count

    if DEBUG: print("Failure time out")
    return None, time.time() - t_start, sample_count


if __name__ == '__main__':
    sim = MultiDrone(num_drones=2, environment_file="environment.yaml")
    paths, runtime, sample_count = bi_rrt(sim, time_limit = 120,  dist_limit = 3)
    print("path points: ", len(paths))

    if paths:
        sim.visualize_paths(paths)
    else:
        raise TimeoutError("Bi-RRT failed to find a path within the time limit")
