#!/usr/bin/env python
import roslib
import rospy
import numpy as np
import pickle
import sys
import math as mth
#import nlopt as opt
from matplotlib import pyplot as plt
from numpy import loadtxt

params = {'axes.labelsize': 'x-large',
          'axes.titlesize': 'xx-large',
          'legend.fontsize': 'x-large',
          'xtick.labelsize': 'x-large',
          'ytick.labelsize': 'x-large'}
plt.rcParams.update(params)


from std_msgs.msg import Float64
from std_msgs.msg import String
from control_msgs.msg import JointControllerState
from sensor_msgs.msg import JointState
from custom_msg.msg import cfallJntData
from custom_msg.msg import cfallErrData
from custom_srvs.srv import cfall_plot_data

#from online_autotune_pid.srv import joint_ctrl_data

class joint_ctrl_node():

    def __init__(self):

        #filename = raw_input('Enter a file name: ')
        #print(filename)

        # ROS subscribers
        self.jointState_sub = rospy.Subscriber("/bigman/joint_states", JointState, self.actJoints_Callback)
        self.cartErr_sub = rospy.Subscriber("/bigman/cart_err", cfallErrData, self.cartErr_Callback)

        # ROS publisher
        self.jointCtrl_pub = rospy.Publisher("/bigman/joint_ctrl_data", cfallJntData, queue_size=1)

        # ROS service
        self.plot_server = rospy.Service('cfall_plot_data_service', cfall_plot_data, self.plot_data_sever)

        # ROS messages
        self.jointState_msg = None
        self.jointCtrl_msg = None
        self.cartErr_msg = None
        self.record_data_flag = False
        self.plot_data_flag = False
        self.readSim = False
        self.count = 1

        # variables
        self.sel_data = []
        self.check_pos = []

        self.jointNam_order = ["LHipLat", "LHipYaw", "LHipSag", "LKneeSag", "LAnkSag", "LAnkLat",
                               "RHipLat", "RHipYaw", "RHipSag", "RKneeSag", "RAnkSag", "RAnkLat",
                               "WaistLat", "WaistSag", "WaistYaw", "LShSag", "LShLat", "LShYaw",
                               "LElbj", "LForearmPlate", "LWrj1", "LWrj2", "NeckYawj", "NeckPitchj",
                               "RShSag", "RShLat", "RShYaw", "RElbj", "RForearmPlate", "RWrj1", "RWrj2"]

        self.chain_index = {'left_leg': (np.linspace(1, 6, 6)).astype(np.int),
                            'right_leg': (np.linspace(7, 12, 6)).astype(np.int),
                            'waist': (np.linspace(13, 15, 3)).astype(np.int),
                            'left_arm': (np.linspace(16, 22, 7)).astype(np.int),
                            'right_arm': (np.linspace(23, 29, 7)).astype(np.int),
                            'neck': (np.linspace(30, 31, 2)).astype(np.int)}

        self.joint_ctrl_data = {'cmd_pos': np.zeros(31),
                                'cmd_torque': np.zeros(31),
                                'cur_pos': [],
                                'cur_torque': [],
                                'cur_vel': []}
        self.cart_err_data = {'curH_pos': [], 'desH_pos': [], 'curH_ort': [], 'desH_ort': [], 'cart_err': []}
        self.plot_data = {'plt_time': [],
                          'cmdJ_pos': [],
                          'curJ_pos': [],
                          'curJ_vel': [],
                          'cmdJ_eff': [],
                          'curJ_eff': [],
                          'desH_ort': [],
                          'curH_ort': [],
                          'desH_pos': [],
                          'curH_pos': [],
                          'cart_err': [],
                          'cur_att_ang': [],
                          'des_att_ang': []}

        self.jointCtrl_sub = []
        for x in range(0, len(self.jointNam_order)):
            topic_name = "/bigman/" + self.jointNam_order[x] + "_position_controller/state"
            self.jointCtrl_sub.append(rospy.Subscriber(topic_name, JointControllerState, self.ctrlJoint_Callback, x))

        self.jState = {'position': [], 'velocity': [], 'torque': []}
        self.jLimits = None
        self.j_cmd = None
        self.loop_rate = 250

        # data file name
        #self.data_filename = '/home/rajesh/catkin_ws/src/online_autotune_pid/configs/joint_pid_data.txt'

        while not rospy.is_shutdown():
             self.extract_JointState()
             rospy.sleep(0.0035)

    def actJoints_Callback(self, msg):
        self.jointState_msg = msg
        self.readSim = True

    def ctrlJoint_Callback(self, msg, ind):
        self.jointCtrl_msg = msg
        self.joint_ctrl_data['cmd_torque'][ind] = self.jointCtrl_msg.command
        self.joint_ctrl_data['cmd_pos'][ind] = self.jointCtrl_msg.set_point

    def cartErr_Callback(self, msg):
        self.cartErr_msg = msg

    def plot_data_sever(self, req):
        self.sel_data = req.req_data
        self.record_data_flag = req.record_data
        self.plot_data_flag = req.plot
        print('Selected data: ')
        print(self.sel_data)
        if self.record_data_flag:
           print('data recording requested !!!')
        elif self.plot_data_flag:
           print('plotting data requested !!!')



    def publish_data(self):
        msg = cfallJntData()
        msg.curJ_pos = self.joint_ctrl_data['cur_pos']
        msg.curJ_vel = self.joint_ctrl_data['cur_vel']
        msg.curJ_eff = self.joint_ctrl_data['cur_torque']
        msg.cmdJ_pos = self.joint_ctrl_data['cmd_pos']
        msg.cmdJ_eff = self.joint_ctrl_data['cmd_torque']
        self.jointCtrl_pub.publish(msg)

    def extract_JointState(self):
        rospy.wait_for_message("/bigman/joint_states", JointState)
        ros_time = rospy.Time.now().to_sec()
        if self.readSim and self.record_data_flag and not self.plot_data_flag:
            tempJ = {}
            tempV = {}
            tempT = {}
            self.count = self.count + 1
            print(self.count)
            for i in range(0, len(self.jointState_msg.position)):
                tempJ[self.jointState_msg.name[i]] = self.jointState_msg.position[i]
                tempV[self.jointState_msg.name[i]] = self.jointState_msg.velocity[i]
                tempT[self.jointState_msg.name[i]] = self.jointState_msg.effort[i]
            self.jState['position'][:] = []
            self.jState['velocity'][:] = []
            self.jState['torque'][:] = []
            # s = 'length of tempJ: ' + repr(len(tempJ))
            # print(s)
            # s = 'length of jState (before): ' + repr(len(self.jState['position']))
            # print(s)
            for j in range(0, len(self.jointNam_order)):
                self.jState['position'].append(tempJ[self.jointNam_order[j]])
                self.jState['velocity'].append(tempV[self.jointNam_order[j]])
                self.jState['torque'].append(tempT[self.jointNam_order[j]])
            #s = 'length of jState (after): ' + repr(len(self.jState['position']))
            # print(s)
            #print(self.jState['torque'])
            self.joint_ctrl_data['cur_pos'][:] = self.jState['position']
            self.joint_ctrl_data['cur_vel'][:] = self.jState['velocity']
            self.joint_ctrl_data['cur_torque'][:] = self.jState['torque']
            #self.check_pos.append(self.jState['position'])
            # print('check_pos: ')
            # print(self.check_pos[0])
            # print(self.check_pos[-1])

            self.plot_data['curJ_pos'].append(self.joint_ctrl_data['cur_pos'][:])
            temp_pos = self.joint_ctrl_data['cmd_pos'].tolist()
            self.plot_data['cmdJ_pos'].append(temp_pos[:])
            self.plot_data['curJ_vel'].append(self.joint_ctrl_data['cur_vel'][:])
            self.plot_data['curJ_eff'].append(self.joint_ctrl_data['cur_torque'][:])
            # print('sensed torque: ')
            # cur_data_mat = np.matrix(self.plot_data['curJ_eff'][:])
            # temp = cur_data_mat[:, 14]
            # print(temp.reshape(1, temp.shape[0]))
            temp_eff = self.joint_ctrl_data['cmd_torque'].tolist()
            self.plot_data['cmdJ_eff'].append(temp_eff[:])
            # cmd_data_mat = np.matrix(self.plot_data['cmdJ_eff'][:])
            # temp = cmd_data_mat[:, 14]
            # print('commanded effort: ')
            # print(self.joint_ctrl_data['cmd_torque'][14])
            # print(temp.reshape(1, temp.shape[0]))
            self.plot_data['plt_time'].append(ros_time)

            self.cart_err_data['curH_pos'] = self.cartErr_msg.curH_pos
            self.cart_err_data['curH_ort'] = self.cartErr_msg.curH_ort
            self.cart_err_data['desH_pos'] = self.cartErr_msg.desH_pos
            self.cart_err_data['desH_ort'] = self.cartErr_msg.desH_ort
            self.cart_err_data['cart_err'] = self.cartErr_msg.cart_err
            self.cart_err_data['cur_att_ang'] = self.cartErr_msg.cur_att_ang
            self.cart_err_data['des_att_ang'] = self.cartErr_msg.des_att_ang

            self.plot_data['cart_err'].append(self.cart_err_data['cart_err'][:])
            self.plot_data['curH_pos'].append(self.cart_err_data['curH_pos'][:])
            self.plot_data['desH_pos'].append(self.cart_err_data['desH_pos'][:])
            self.plot_data['cur_att_ang'].append(self.cart_err_data['cur_att_ang'][:])
            self.plot_data['des_att_ang'].append(self.cart_err_data['des_att_ang'][:])

            self.publish_data()
        elif self.plot_data_flag:
            self.plot_data_func()
            self.plot_data_flag = False

    def plot_data_func(self):
        print('data plotted here !!!')
        self.plot_joint(['curJ_pos', 'cmdJ_pos'])
        #self.plot_joint(['curJ_vel'])
        #self.plot_joint(['curJ_eff', 'cmdJ_eff'])
        self.plot_cart_err()
        self.plot_att_angle()
        plt.show()

    def plot_joint(self, data_name):
        cur_data_mat = np.matrix(self.plot_data[data_name[0]][:])
        if len(data_name) > 1:
           cmd_data_mat = np.matrix(self.plot_data[data_name[1]][:])
        time = np.array(self.plot_data['plt_time'][:])
        time[:] = time[:] - time[0]
        temp_name = self.chain_index.keys()
        print('enters here!!')
        for k in range(0, len(self.chain_index)):
            if temp_name[k] == "waist" or temp_name[k] == "left_arm" or temp_name[k] == "left_leg":
                print(k)
                print(temp_name[k])
                index = self.chain_index[temp_name[k]]
                print(index)
                if len(index) > 3:
                    n_r = 2
                    n_c = len(index)/n_r
                    n_r = n_r + (len(index) % n_c)
                else:
                    n_r = 1
                    n_c = len(index)
                for x in range(0, len(index)):
                    plt.figure(k+1)
                    ax = plt.subplot(n_r, n_c, x+1)
                    ax.set_title(self.jointNam_order[index[x]-1])
                    if len(data_name) > 1:
                        p1, p2 = ax.plot(time, np.around(cur_data_mat[:, index[x]-1], decimals=3), 'r',
                                     time, np.around(cmd_data_mat[:, index[x]-1], decimals=3), 'g')
                        ax.legend((p1, p2), ('cur', 'ref'), loc='upper right', shadow=True)
                    else:
                        p1 = ax.plot(time, np.around(cur_data_mat[:, index[x] - 1], decimals=3), 'r')
                        ax.legend(p1, 'cur', loc='upper right', shadow=True)
                    if x == 1 or x == 4 or x == 7:
                        plt.xlabel('Time')
                    if (x % 3) == 0:
                        if data_name[0] == "curJ_pos":
                            plt.ylabel('Joint Position [rad]')
                        elif data_name[0] == "curJ_eff":
                            plt.ylabel('Joint Torque [Nm]')
                        else:
                            plt.ylabel('Joint Velocity [rad/s]')
            plt.suptitle(temp_name[k])

    def plot_cart_err(self):
        cart_data_mat = np.matrix(self.plot_data['cart_err'][:])
        curH_data_mat = np.matrix(self.plot_data['curH_pos'][:])
        desH_data_mat = np.matrix(self.plot_data['desH_pos'][:])
        sub_title = ['Xpos', 'Ypos', 'Zpos']
        time = np.array(self.plot_data['plt_time'][:])
        time[:] = time[:] - time[0]
        n_r = 1
        n_c = 3
        for k in range(0, n_c):
            plt.figure(len(self.chain_index)+1)
            ax = plt.subplot(n_r, n_c, k + 1)
            if k < 3:
               ax.set_title(sub_title[k])
            p1, p2, p3 = ax.plot(time, np.around(cart_data_mat[:, k+3], decimals=3), 'k',
                                 time, np.around(curH_data_mat[:, k], decimals=3), 'r',
                                 time, np.around(desH_data_mat[:, k], decimals=3), 'g')
            ax.legend((p1, p2, p3), ('err', 'cur', 'ref'), loc='upper right', shadow=True)
            if k == 1:
               plt.xlabel('time [s]')
            elif k == 0:
               plt.ylabel('distance [m]')       
       
        for k in range(0, n_c):
            plt.figure(len(self.chain_index)+2) 
            ax2 = plt.subplot(n_r, n_c, k + 1)
            if k < 3:
               ax.set_title(sub_title[k])
            p4, p5 = ax2.plot(time, np.around(cart_data_mat[:, k+6], decimals=3), 'k',
                              time, np.around(cart_data_mat[:, k+9], decimals=3), 'k--')
            ax2.legend((p4, p5), ('elb_err', 'shldr_err'), loc='upper right', shadow=True)
            if k == 1:
               plt.xlabel('time [s]')
            elif k == 0:
               plt.ylabel('error [m]')

    def plot_att_angle(self):
        cur_att_ang_mat = np.matrix(self.plot_data['cur_att_ang'][:])
        des_att_ang_mat = np.matrix(self.plot_data['des_att_ang'][:])
        sub_title = ['Angle 1', 'Angle 2']
        time = np.array(self.plot_data['plt_time'][:])
        time[:] = time[:] - time[0]
        n_r = 1
        n_c = 2
        for k in range(0, n_c):
            plt.figure(len(self.chain_index)+3)
            ax = plt.subplot(n_r, n_c, k + 1)
            if k < n_c:
               ax.set_title(sub_title[k])
            p1, p2 = ax.plot(time, np.around(cur_att_ang_mat[:, k], decimals=3), 'r',
                             time, np.around(des_att_ang_mat[:, k], decimals=3), 'g')
            ax.legend((p1, p2), ('cur', 'ref'), loc='upper right', shadow=True)
            plt.xlabel('time [s]')
            plt.ylabel('angle [rad]')  


if __name__ == '__main__':
    rospy.init_node('joint_ctrl_node')
    try:
        ne = joint_ctrl_node()
    except rospy.ROSInterruptException: pass
