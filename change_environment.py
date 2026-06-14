import numpy as np

from bi_rrt import bi_rrt
from multi_drone import MultiDrone

def mean_confidence_interval_95(data : list):
    if len(data) == 0:
        return 0, 0
    data_array = np.array(data)
    mean = np.mean(data_array)
    se = np.std(data_array) / np.sqrt(len(data_array))
    ci95 = 1.96 * se
    return mean, ci95

ENV_NUM = 5
TEST_ROUND = 30
DIST_LIMIT = 3
TIME_LIMIT = 120
DRONE_NUM = 5

for i in range(ENV_NUM):

    env = f"environment_q4_{i+1}.yaml"

    env_runtime = []
    env_samples = []
    env_nodes_success = []
    env_nodes_all = []
    env_success = 0

    for r in range(TEST_ROUND):
        print(f"\r[{env}]        --test round {r+1}", end=" ")
        sim = MultiDrone(num_drones=DRONE_NUM, environment_file=env)
        paths, runtime, sample_count = bi_rrt(sim, time_limit=TIME_LIMIT, dist_limit=DIST_LIMIT)

        env_runtime.append(runtime)
        env_samples.append(sample_count)
        if paths is not None:
            env_nodes_success.append(len(paths))
            env_nodes_all.append(len(paths))
            env_success += 1
        else:
            env_nodes_all.append(0)


    # calculate statistic value
    mean_time, ci95_time = mean_confidence_interval_95(env_runtime)
    mean_samples, ci95_samples = mean_confidence_interval_95(env_samples)
    mean_nodes_success, ci95_nodes_success = mean_confidence_interval_95(env_nodes_success)
    mean_nodes_all, ci95_nodes_all = mean_confidence_interval_95(env_nodes_all)
    success_rate = env_success / TEST_ROUND

    print(f"\r[{env}]                        ")
    print(f" Success rate: {success_rate*100:.1f}%")
    print(f" Runtime: {mean_time:.2f} ± {ci95_time:.2f} sec")
    print(f" Sample count: {mean_samples:.1f} ± {ci95_samples:.1f}")
    print(f" Path nodes (success only): {mean_nodes_success:.1f} ± {ci95_nodes_success:.1f}")
    print(f" Path nodes (all runs): {mean_nodes_all:.1f} ± {ci95_nodes_all:.1f}\n")

