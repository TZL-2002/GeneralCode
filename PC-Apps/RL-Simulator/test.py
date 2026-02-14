import numpy as np
import torch
import time
from env_wrapper import QuadSimEnv
import argparse
import matplotlib.pyplot as plt
import seaborn as sns
import os

sns.set_theme(style="darkgrid")

seed = 111
np.random.seed(seed)
torch.manual_seed(seed)
torch.cuda.manual_seed_all(seed)

device = torch.device("cuda" if torch.cuda.is_available() else "cpu")

def ppo_test(sim_time=10, render=True):
    
    env = QuadSimEnv(render=render)
    env.max_sim_time = sim_time

    model_path = os.path.join(os.path.dirname(__file__), 'data', 'lstm', 'lstm_s0', 'pyt_save', 'modelckpt_25.0M.pt')
    power_predictor = torch.load(model_path, weights_only=False).to(device)

    # Script path:
    os.chdir(os.path.dirname(os.path.abspath(__file__)))
    
    #sim_freq = 50
    sim_freq = env.sim_freq

    test_steps = int(sim_time * sim_freq)

    env.init_pos = np.array([1.0, 1.0, 0.0])
    env.init_att = np.array([-np.pi/4, 0.0, 0.0])
    env.hover_att = np.array([0.0, 0.0, 0.0])
    env.hover_pos = np.array([0.0, 0.0, 1.5])


    positions = np.zeros((test_steps, 3))
    desired_positions = np.zeros((test_steps, 3))
    attitudes = np.zeros((test_steps, 3))
    desired_attitudes = np.zeros((test_steps, 3))
    angular_velocities = np.zeros((test_steps, 3))
    linear_velocities = np.zeros((test_steps, 3))
    accelerations = np.zeros((test_steps, 3))
    
    angvel_cmds = np.zeros((test_steps, 3))
    thrust_cmds = np.zeros((test_steps, 1))
    power_estimates = np.zeros((test_steps, 1))
    power_gts = np.zeros((test_steps, 1))

    obs = env.reset()
    external_force = np.array([0.0, 0.0, 0.0])
    external_torque = np.array([0.0, 0.0, 0.0])

    print("traj_theta: ", env.traj_theta)
    print("traj_radius: ", env.traj_radius)

    for ep_len in range(test_steps):
        # time.sleep(1/sim_freq)
        power_est = power_predictor(torch.as_tensor(np.expand_dims(obs, axis=0), dtype=torch.float32).to(device))
        obs, power, done, _, info = env.step(external_force, external_torque)
        
        positions[ep_len] = env.position
        desired_positions[ep_len] = env.des_pos
        linear_velocities[ep_len] = env.linear_velo
        attitudes[ep_len] = env.attitude
        desired_attitudes[ep_len] = env.des_att
        angular_velocities[ep_len] = env.ang_velo
        accelerations[ep_len] = env.acc
        power_estimates[ep_len] = power_est.detach().cpu().numpy().squeeze() * 200
        power_gts[ep_len] = env.assumed_power
        angvel_cmds[ep_len] = env.act[1:]  * 2 * np.pi
        thrust_cmds[ep_len] = env.act[0] * 9.81

            
    fig, axs = plt.subplots(4, 2, figsize=(20, 15))
    start_idx = 110

    colors = ["r", "g", "b"]

    axs[0][0].plot(positions[start_idx:, 0], color='r', label=f'pos_x')
    # axs[0][0].plot(desired_positions[:, 0], color='r', linestyle='--', label=f'des_pos_x')
    axs[0][0].plot(positions[start_idx:, 1], color='g', label=f'pos_y')
    # axs[0][0].plot(desired_positions[:, 1], color='g', linestyle='--', label=f'des_pos_y')
    axs[0][0].plot(positions[start_idx:, 2], color='b', label=f'pos_z')
    # axs[0][0].plot(desired_positions[:, 2], color='b', linestyle='--', label=f'des_pos_z')
    print("RMSE of position: ", np.sqrt(np.mean((positions - desired_positions) ** 2)))
    axs[0][0].set_title('Position')
    axs[0][0].set_xlabel('Time Step')
    axs[0][0].set_ylabel('Position (m)')
    axs[0][0].legend()
    from utils.hiper_utils import ypr_to_quat, ypr_to_R
    att_error = np.zeros((attitudes.shape[0]))
    for i in range(attitudes.shape[0]):
        att_error[i] = np.abs(np.arccos(np.clip((np.trace(ypr_to_R(attitudes[i]) @ ypr_to_R(desired_attitudes[i]).T) - 1.0) * 0.5, -1.0, 1.0)))
    print("RMSE of attitude: ", np.sqrt(np.mean(att_error ** 2)))

    axs[0][1].plot(attitudes[start_idx:, 2] * 180 / np.pi, color='r', label=f'att_roll')
    # axs[0][1].plot(desired_attitudes[:, 0] * 180 / np.pi, color='r', linestyle='--', label=f'des_att_yaw')
    axs[0][1].plot(attitudes[start_idx:, 1] * 180 / np.pi, color='g', label=f'att_pitch')
    # axs[0][1].plot(desired_attitudes[:, 1] * 180 / np.pi, color='g', linestyle='--', label=f'des_att_pitch')
    axs[0][1].plot(attitudes[start_idx:, 0] * 180 / np.pi, color='b', label=f'att_yaw')
    # axs[0][1].plot(desired_attitudes[:, 2] * 180 / np.pi, color='b', linestyle='--', label=f'des_att_roll')
    axs[0][1].set_title('Attitude (Euler Angles)')
    axs[0][1].set_xlabel('Time Step')
    axs[0][1].set_ylabel('deg')
    axs[0][1].legend()

    for i in range(3):
        axs[1][0].plot(linear_velocities[start_idx:, i], color=colors[i], label=f'vel_{["x", "y", "z"][i]}')
    axs[1][0].set_title('Linear Velocity')
    axs[1][0].set_xlabel('Time Step')
    axs[1][0].set_ylabel('Linear Velocity (m/s)')
    axs[1][0].legend()

    for i in range(3):
        axs[1][1].plot(angular_velocities[start_idx:, i], color=colors[i], label=f'vel_{["x", "y", "z"][i]}')
    axs[1][1].set_title('Angular Velocity')
    axs[1][1].set_xlabel('Time Step')
    axs[1][1].set_ylabel('Angular Velocity (rad/s)')
    axs[1][1].legend()

    for i in range(3):
        axs[2][0].plot(angvel_cmds[start_idx:, i], color=colors[i], label=f'angvel_{["x", "y", "z"][i]}')
    axs[2][0].set_title('Angular Velocity Commands')
    axs[2][0].set_xlabel('Time Step')
    axs[2][0].set_ylabel('Angular Velocity Command')
    axs[2][0].legend()
    
    for i in range(1):
        axs[2][1].plot(thrust_cmds[start_idx:], color=colors[i], label=f'thrust')
    axs[2][1].set_title('Thrust Commands')
    axs[2][1].set_xlabel('Time Step')
    axs[2][1].set_ylabel('Thrust Command')
    axs[2][1].legend()

    for i in range(3):
        axs[3][0].plot(accelerations[start_idx:, i], color=colors[i], label=f'acc_{["x", "y", "z"][i]}')
    axs[3][0].set_title('Acceleration')
    axs[3][0].set_xlabel('Time Step')
    axs[3][0].set_ylabel('Acceleration (m/s^2)')
    axs[3][0].legend()

    
    axs[3][1].plot(power_estimates[start_idx:], color='r', label=f'power_est')
    axs[3][1].plot(power_gts[start_idx:], color='g', label=f'power_gt')
    axs[3][1].set_title('World Wind Velocity')
    axs[3][1].set_xlabel('Time Step')
    axs[3][1].set_ylabel('World Wind Velocity (m/s)')
    axs[3][1].legend()

    plt.tight_layout()
    plt.show()

    print("Simulation complete.")


if __name__ == '__main__':

    ppo_test()