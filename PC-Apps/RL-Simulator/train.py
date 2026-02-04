import numpy as np
import torch
from torch.optim import Adam
import time
from utils.nn_core import *
from utils.utils import *
from env_wrapper import QuadSimEnv
import argparse
# import wandb
import matplotlib.pyplot as plt
import random
import seaborn as sns
import math

sns.set_style('darkgrid')

class ReplayBuffer:

    def __init__(self, obs_dim, waypoint_time_gap, waypoint_dim, sim_freq, size, power_dim=1):


        self.pred_steps = int(waypoint_time_gap * waypoint_dim * sim_freq)
        self.sim_freq = sim_freq
        self.power_dim = power_dim
        self.obs_dim = obs_dim

        self.obs_buf = np.zeros(combined_shape(size, self.obs_dim), dtype=np.float64)
        # self.obs_w_history_buf = np.zeros(combined_shape(size, (history_dim, obs_dim)), dtype=np.float32)
        self.power_gt_buf = np.zeros(combined_shape(size, self.power_dim), dtype=np.float64)
        self.power_iter_buf = np.zeros(combined_shape(size, self.power_dim), dtype=np.float64)
        self.tail_power_gt_buf = np.zeros(combined_shape(self.pred_steps, self.power_dim), dtype=np.float64)
        self.ptr, self.tail_ptr, self.path_start_idx, self.path_last_start_idx, self.max_size = 0, 0, 0, 0, size

        print("Buffer initialized with size: {}".format(size))
        print("Pred steps: {} \t Sim freq: {} \t Waypoint time gap: {} \t Waypoint dim: {}".format(self.pred_steps, self.sim_freq, waypoint_time_gap, waypoint_dim))
    
    def store(self, obs, power_gt):
        # assert self.ptr < self.max_size     # buffer has to have room so you can store
        power_gt = 0 if abs(power_gt) >= 2e3 else power_gt
        self.obs_buf[self.ptr] = obs
        self.power_gt_buf[self.ptr] = power_gt
        self.ptr += 1   

    def finish_path(self):
        path_slice = slice(self.path_start_idx, self.ptr)
        self.path_start_idx = self.ptr

    def store_tail_power_gt(self, power_gt):
        power_gt = 0 if abs(power_gt) >= 2e3 else power_gt
        self.tail_power_gt_buf[self.tail_ptr] = power_gt
        self.tail_ptr += 1

    def finish_tail(self):
        complete_power_gt = np.concatenate([self.power_gt_buf[self.path_last_start_idx:self.path_start_idx], self.tail_power_gt_buf], axis=0)
        cumsum_power_slice = (finite_horizon_cumsum(complete_power_gt, self.pred_steps) / self.pred_steps)[:(self.path_start_idx - self.path_last_start_idx)]
        
        self.power_iter_buf[self.path_last_start_idx:self.path_start_idx] = (cumsum_power_slice - np.mean(cumsum_power_slice)) / 200
        self.path_last_start_idx = self.path_start_idx
        self.tail_ptr = 0

    def get(self):
        # assert self.ptr == self.max_size    # buffer has to be full before you can get
        self.ptr, self.path_start_idx = 0, 0
        data = dict(obs=self.obs_buf, power_iter=self.power_iter_buf)
        return {k: torch.as_tensor(v, dtype=torch.float32) for k, v in data.items()}

    def reset(self):
        self.obs_buf = np.zeros(combined_shape(self.max_size, self.obs_dim), dtype=np.float64)
        self.power_gt_buf = np.zeros(combined_shape(self.max_size, self.power_dim), dtype=np.float64)
        self.power_iter_buf = np.zeros(combined_shape(self.max_size, self.power_dim), dtype=np.float64)
        self.tail_power_gt_buf = np.zeros(combined_shape(self.pred_steps, self.power_dim), dtype=np.float64)
        self.ptr, self.tail_ptr, self.path_start_idx, self.path_last_start_idx = 0, 0, 0, 0


def learning_curve_display(epoch, last_show_num, logger, eval_rew_list, seed, plot=True):

    mean_reward = np.mean(logger.epoch_dict['EpRet'])
    eval_rew_list.append(mean_reward)

    if epoch / last_show_num > 1.05 and plot:
        plt.cla()
        plt.plot(eval_rew_list[1:], label="Rewards")
        plt.title("Rewards -- Seed: {}".format(seed))
        plt.legend()
        plt.pause(0.0001)
        last_show_num = epoch
    
    return eval_rew_list, last_show_num

def train(
        seed=0, 
        steps_per_epoch=50000,
        epochs=1000, 
        logger_kwargs=dict(),
        lr=3e-4,
        update_iters=10):

    # setup_pytorch_for_mpi()

    # Set up logger and save configuration
    logger = EpochLogger(**logger_kwargs)
    logger.save_config(locals())

    # Random seed
    torch.manual_seed(seed)
    torch.cuda.manual_seed_all(seed)
    np.random.seed(seed)
    random.seed(seed)

    # Instantiate environment   
    obs_dim = env.obs_dim
    power_dim = 1
    act_dim = env.act_dim


    waypoint_time_gap = env.waypoint_time_gap
    waypoint_dim = env.waypoint_dim
    sim_freq = env.sim_freq

    max_ep_len = (env.max_sim_time - waypoint_time_gap * waypoint_dim) * sim_freq

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    # device = torch.device("cpu")
    print('Start train model on: {}'.format(device))

    if args.exp_name == 'lstm':
        power_estimator = LSTMEstimator(obs_dim, hidden_size=64, num_layers=2, output_dim=power_dim, dropout=0.0).to(device)
    elif args.exp_name == 'gru':
        power_estimator = GRUEstimator(obs_dim, hidden_size=64, num_layers=2, output_dim=power_dim, dropout=0.0).to(device)
    else:
        raise ValueError("Invalid model name")

    logger.setup_pytorch_saver(power_estimator)
    var_counts = tuple(count_vars(module) for module in [power_estimator])
    logger.log('\nNumber of parameters of power estimator: %d' % var_counts)

    buffer_size = int(steps_per_epoch)
    buffer = ReplayBuffer(obs_dim, waypoint_time_gap, waypoint_dim, sim_freq, buffer_size, power_dim)

    optimizer = Adam(power_estimator.parameters(), lr=lr)
    print("==================== Begin a New Training ====================")


    def update_power_estimator(buffer, power_estimator, optimizer, update_iters = 1):
        data = buffer.get()
        data = {k: v.to(device) for k, v in data.items()}
        obs, power_iter = data['obs'], data['power_iter']

        for i in range(update_iters):
            optimizer.zero_grad(set_to_none=True)
            power_pred = power_estimator(obs)
            mse_loss = F.mse_loss(power_pred, power_iter)

            mse_loss.backward()
            torch.nn.utils.clip_grad_norm_(power_estimator.parameters(), 1.0)
            optimizer.step()
        logger.store(StopIter=i)
        logger.store(LossPowerEst=mse_loss.item())

    # Prepare for interaction with environment
    start_time = time.time()
    obs = env.reset()
    ep_len = 0
    # Main loop: collect experience in env and update/log each epoch
    for epoch in range(epochs):
        
        external_force = np.array([0.0, 0.0, 0.0])
        external_torque = np.array([0.0, 0.0, 0.0])

        for t in range(steps_per_epoch):
            
            obs, power_gt, done, _, info = env.step(external_force, external_torque)
            buffer.store(obs, power_gt)
            ep_len += 1
            timeout = ep_len == max_ep_len
            terminal = done or timeout
            epoch_ended = (t == steps_per_epoch - 1)


            if terminal or epoch_ended:
                buffer.finish_path()
                if terminal:
                    logger.store(EpLen=ep_len)
                    for t_tail in range(int(waypoint_time_gap * waypoint_dim * sim_freq)):
                        obs, power_gt, done, _, info = env.step(external_force, external_torque)
                        buffer.store_tail_power_gt(power_gt)
                        if t_tail == int(waypoint_time_gap * waypoint_dim * sim_freq - 1):
                            buffer.finish_tail()
                            # print("Finish tail")
                obs = env.reset()
                ep_len = 0


        #     if len(eval_rew_list) > 1 and eval_rew_list[-1] >= max(eval_rew_list[:-1]):
        #         logger.save_state({'env': env}, str_info='best')
        #         print('--- Find the Best Performance Model! Saved. ---')

        if (epoch + 1) % 100 == 0:
            timestep_in_million = (epoch+1) * steps_per_epoch / 1e6
            logger.save_state({'env': env}, str_info='ckpt_{:.1f}M'.format(timestep_in_million))
            print('--- Save the Model at checkpoint {:.1f}M steps ---'.format(timestep_in_million))

        update_power_estimator(buffer, power_estimator, optimizer, update_iters=update_iters)
        buffer.reset()

        # Log info about epoch
        logger.log_tabular('Epoch', epoch)
        logger.log_tabular('TotalEnvInteracts', (epoch+1)*steps_per_epoch)
        logger.log_tabular('Time', (time.time()-start_time)/3600)
        logger.log_tabular('LossPowerEst', average_only=True)
        logger.dump_tabular()


    env.renderClose()

if __name__ == '__main__': 
    
    parser = argparse.ArgumentParser()
    parser.add_argument('--seed', '-s', type=int, default=0)
    parser.add_argument('--steps_per_epoch', type=int, default=25000)
    parser.add_argument('--epochs', type=int, default=1000)
    parser.add_argument('--exp_name', type=str, default='gru')
    parser.add_argument('--render', type=bool, default=True)
    parser.add_argument('--lr', type=float, default=1e-4)
    parser.add_argument('--update_iters', type=int, default=5)
    args = parser.parse_args()

    env = QuadSimEnv(render=args.render)
    logger_kwargs = setup_logger_kwargs(args.exp_name, args.seed)
    
    train(seed=args.seed, 
            steps_per_epoch=args.steps_per_epoch, 
            epochs=args.epochs,   
            logger_kwargs=logger_kwargs,
            lr=args.lr,
            update_iters=args.update_iters)