# This file is used to wrap the CPP-based RL-Simulator into Gym-format Env.

from __future__ import print_function, division
from tkinter import Y

import numpy as np

import gymnasium as gym
from gymnasium import spaces
from scipy.spatial.transform import Rotation as R
import pybullet as p
import pybullet_data
from utils.hiper_utils import ypr_to_quat, ypr_to_R
from utils.wind_utils import DrydenGust
# from utils.traj_gen_utils import ref_state, get_initial_pos, get_initial_att
# from utils.traj_barrelroll import generate_roll_trajectory
# from utils.traj_ellipticalflip import generate_flip_trajectory

import sys
from ruamel.yaml import YAML

#build_dir = "/home/rich/GeneralCode/Build/PC-Apps/RL-Simulator"
build_dir = "/home/ziling/Documents/Repos/LabCode/GeneralCode/Build/PC-Apps/RL-Simulator"
sys.path.append(build_dir)

import pybind_wrapper as pw

def numpy_to_vec3d(np_array):
    return pw.Vec3d(np_array[0], np_array[1], np_array[2])

def vec3d_to_numpy(vec3d):
    return np.array([vec3d.x, vec3d.y, vec3d.z])

class QuadSimEnv(gym.Env):
    
    def __init__(self, render=True):
        self.sim_freq = 50
        self.vehicle_id = 121
        # self.history_dim = 10


        # state variables
        self.position = np.zeros(3)
        self.linear_velo = np.zeros(3)
        self.attitude = np.zeros(3)
        self.ang_velo = np.zeros(3)
        self.acc = np.zeros(3)

        self.hover_pos = np.array([0, 0, 1.0])
        self.hover_att = np.array([0, 0, 0])

        self.traj_radius = 0.5
        self.traj_theta = 0.0

        self.wind = DrydenGust(dt=1/self.sim_freq, avg_wind=np.array([0, 0, 0]), sig_wind=np.array([1, 1, 1]), altitude=2.0)
        self.wind_avg = np.zeros(3)
        self.wind_vec = np.zeros(3)

        self.des_pos = np.zeros(3)
        self.des_att = np.zeros(3)
        self.des_velo = np.zeros(3)
        self.des_ang_velo = np.zeros(3)

        self.waypoint_dim = 5 #
        self.waypoint_time_gap = 0.1 # in seconds
        
        # initial state
        self.init_pos = np.zeros(3)
        self.init_att = np.zeros(3)

        self.ep_len = 0

        self.battery_voltage = 0.0
        self.battery_current = 0.0
        self.assumed_power = 0.0


        self.obs_dim = 21 + self.waypoint_dim * 4  # basic obs + waypoint obs (3d position + yaw)
        # self.state_dim = 44 # 43
        self.act_dim = 4
        self.act = np.zeros(self.act_dim)
        self.last_act = np.zeros(self.act_dim)
        self.obs = np.zeros(self.obs_dim)

        self.acc_offset = np.zeros(3)
        self.gyro_offset = np.zeros(3)

        self.act_min, self.act_max = -1, +1
        act_lower_bound = np.array(self.act_min * np.ones(self.act_dim))
        act_upper_bound = np.array(self.act_max * np.ones(self.act_dim))
        
        self.action_space = spaces.Box(low=act_lower_bound, high=act_upper_bound, dtype=np.float64)

        self.obs_min, self.obs_max = -10, +10
        obs_lower_bound = np.array(self.obs_min * np.ones(self.obs_dim))
        obs_upper_bound = np.array(self.obs_max * np.ones(self.obs_dim))
        
        self.observation_space = spaces.Box(low=obs_lower_bound, high=obs_upper_bound, dtype=np.float64)

        # self.obs_w_history = np.zeros((self.history_dim, self.obs_dim))

        self.eps = 1e-6

        self.max_sim_time = (10 + self.waypoint_time_gap * self.waypoint_dim)
        self.env = pw.QuadSimEnv()
        self.env.initialize(self.max_sim_time, self.vehicle_id)


        self.getQuadState()

        self.render = render
        if self.render:
            self.renderInit()
        return


    def reset(self, seed=None, options=None):
        self.env.initialize(self.max_sim_time, self.vehicle_id)
        self.ep_len = 0
        self.acc_offset = np.random.uniform(-0.05, 0.05, 3)
        # self.gyro_offset = np.random.uniform(-0.75, 0.75, 3)

        self.init_pos = np.array([0, 0, 0])
        self.init_att = np.array([0, 0, 0])

        self.traj_radius = np.random.uniform(1.0, 4.0)
        self.traj_theta = np.random.uniform(-np.pi, np.pi)
        # self.init_pos = np.array([0, 0, 0])
        # self.init_att = np.array([0, 0, 0]) # YPR

        self.traj_center = np.array([0, 0, 5.0])

        self.hover_pos = np.array([
            self.traj_radius*np.cos(self.traj_theta),
            0,
            self.traj_radius*np.sin(self.traj_theta)
        ]) + self.traj_center

        self.hover_att = np.array([np.random.uniform(-np.pi, np.pi), 0, 0])

        
        # self.hover_pos = np.array([0, 0, np.random.uniform(0.5, 1.5)])
        # self.hover_att = np.array([0, 0, 0])
       

        self.des_velo = np.zeros(3) 
        self.des_ang_velo = np.zeros(3)
        self.env.reset(numpy_to_vec3d(self.init_pos), self.init_att[0])
        self.act = np.zeros(self.act_dim)
        self.last_act = np.zeros(self.act_dim)

        self.wind_avg = np.array([np.random.uniform(-2, 2), np.random.uniform(-2, 2), np.random.uniform(-2, 2)])
        self.wind = DrydenGust(dt=1/self.sim_freq, avg_wind=self.wind_avg, sig_wind=np.array([10, 10, 10]), altitude=2.0)

        self.getObs()

        # self.obs_w_history = np.concatenate([np.zeros((self.history_dim-1, self.obs_dim)), self.obs.reshape(1, -1)])

        # self.rewards_buf = {name: 0 for name in self.cfg['rewards']['names']}
        # self.rewards_names = self.cfg['rewards']['names']
        # info = {}  # if you want to add any info
        # return self.obs_w_history.flatten(), self.priv_obs_w_history.flatten(), info
        return self.obs


    def initialize(self):
        self.env.initialize()


    def step(self,
            external_force = np.array([0.0, 0.0, 0.0]), 
            external_torque = np.array([0.0, 0.0, 0.0])):

        self.ep_len += 1
        # for step in range(self.step_per_ctrl):
        self.wind_vec = self.wind.update(1/self.sim_freq, self.position)

        self.getObs()
        # self.obs_w_history = np.concatenate([self.obs_w_history[1:], self.obs.reshape(1, -1)])

        self.last_act = self.act
        self.env.step(
            numpy_to_vec3d(self.des_pos),
            numpy_to_vec3d(self.des_velo),
            self.des_att[0],
            numpy_to_vec3d(self.wind_vec),
            numpy_to_vec3d(external_force), 
            numpy_to_vec3d(external_torque))
        if self.render:
            self.renderUpdate()
        truncated = False

        info = {}
        if self.env.done():
            eplen = self.ep_len
            epinfo = {"l": eplen}
            info["episode"] = epinfo

        # print("Python: Position ", self.position)
        # print("Python: Attitude ", self.attitude)
        # print("Python: Action", self.act)
            
        return self.obs, self.assumed_power, self.env.done(), truncated, info.copy()
        
    
    def getObs(self):

        self.getQuadState() # update the state variables
        self.des_pos, self.des_att = self.getPlanner()
        
        obs = self.env.getObservation()

        self.obs = obs[::]
        self.act = obs[-self.act_dim:]
        # self.low_level_act = self.obs[-(self.actuator_dim+self.act_dim):-self.act_dim]
        # state_est_noise = np.random.normal(0, 0.01, (self.obs_dim-self.act_dim-self.actuator_dim-4))
        pos_noise = np.random.normal(0, 0.005, 3) # in meters
        att_noise = np.random.normal(0, 0.005, 3) # in radians
        vel_noise = np.random.normal(0, 0.02, 3) # in m/s
        # ang_vel_noise = np.random.normal(0, 0.02, 3) # in rad/s
        # acc_noise = self.acc_offset + np.random.normal(0, 0., 3) # in m/s^2 / 9.81  # The noise of IMU and Rategyro is set in the CPP Env.
        # gyro_noise = self.gyro_offset + np.random.normal(0, 0.05, 3)
        # state_est_noise = np.random.normal(0, 0.01, (self.obs_dim-self.act_dim-self.actuator_dim))
        # obs_noise = np.concatenate([state_est_noise, np.zeros(self.act_dim+self.actuator_dim)])
        obs_noise = np.concatenate([pos_noise, att_noise, vel_noise, np.zeros(self.act_dim+8+self.waypoint_dim*4)])
        
        for i in range(self.waypoint_dim):
            des_pos, des_att = self.getPlanner(self.waypoint_time_gap * (i+1))
            rel_pos = self.position - des_pos
            rel_att = self.attitude - des_att
            self.obs = np.concatenate([self.obs, rel_pos, np.array([rel_att[0]])])
        self.obs += obs_noise

        return 
    
    
    def getQuadState(self):

        self.state = self.env.getVehicleState()
        self.position = np.array(self.state[:3])
        self.attitude = np.array(self.state[3:6])
        self.linear_velo = np.array(self.state[6:9])
        self.ang_velo = np.array(self.state[9:12])
        self.acc = np.array(self.state[12:15])
        self.battery_voltage = self.state[15]
        self.battery_current = self.state[16]
        self.assumed_power = self.state[17]
        return
    

    def getQuadParams(self):
        mass = self.env.quad._mass
        inertia = self.env.quad._inertiaMatrix
        external_force = self.env.quad._externalForce
        external_torque = self.env.quad._externalTorque
        return mass, inertia, external_force, external_torque

    def getPlanner(self, waypoint_time=0.0):
        # this function is used to generate the desired position/velocity/attitude/bodyrate commands for the RL controller
        
        timer = self.ep_len / self.sim_freq + waypoint_time
        if timer <= self.max_sim_time / 4:
            frac = timer / (self.max_sim_time / 4)
            des_pos = self.init_pos * (1 - frac) + self.hover_pos * frac
            # des_velo = (self.hover_pos - self.init_pos) / (self.max_sim_time / 4)
            des_att = self.init_att * (1 - frac) + frac * self.hover_att

        else: 
            frac = (timer - self.max_sim_time / 4) / (3 * self.max_sim_time / 4)
            phase = frac * 2.2 * np.pi
            des_pos = np.array([
                self.traj_radius*np.cos(self.traj_theta)*np.cos(phase),
                self.traj_radius*np.sin(phase),
                self.traj_radius*np.sin(self.traj_theta)*np.cos(phase)
            ]) + self.traj_center
            des_att = self.hover_att

        return des_pos, des_att

    def renderInit(self):
        self.physicsClient = p.connect(p.GUI)  
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        #self.quadcopterID = p.loadURDF("/home/rich/GeneralCode/PC-Apps/RL-Simulator/assets/quad.urdf", self.position, useFixedBase=False)
        self.quadcopterID = p.loadURDF("/home/ziling/Documents/Repos/LabCode/GeneralCode/PC-Apps/RL-Simulator/assets/quad.urdf", self.position, useFixedBase=False)
    
     
    def renderUpdate(self):
        quat = ypr_to_quat(self.attitude)
        p.resetBasePositionAndOrientation(self.quadcopterID, self.position, quat)
        p.stepSimulation()


    def renderClose(self):
        p.disconnect()