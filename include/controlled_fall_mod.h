#ifndef _CONTROLLED_FALL_MOD_H
#define _CONTROLLED_FALL_MOD_H

#include <iostream>
#include <fstream>
#include <string>
#include <Eigen/Dense>
#include <Eigen/Core>
#include <Eigen/src/Core/DenseBase.h>
#include <Eigen/Geometry>
#include "ros/ros.h"
#include "std_msgs/String.h"
#include <sstream>
#include <iostream>
#include <urdf/model.h>
#include <rbdl/rbdl_config.h>
#include <rbdl/rbdl.h>
#include <rbdl/Model.h>
#include <rbdl/addons/urdfreader/urdfreader.h>
#include <rbdl/Joint.h>
#include <ecl/geometry.hpp>
#include <Robot_Model.h>
#include "std_msgs/String.h"
#include "std_msgs/Float64.h"
#include <std_msgs/UInt32.h>
#include <sensor_msgs/JointState.h>
#include <gazebo_msgs/ModelStates.h>
#include <sensor_msgs/Imu.h>
#include <std_srvs/Empty.h>
#include <ros/package.h>
#include <tf/tf.h>
#include "kdl_conversions/kdl_msg.h" //backwards compatability for deprecated methods
#include "tf/transform_datatypes.h"
#include "kdl/frames.hpp"
#include <custom_srvs/InitCtrlFall.h>
#include <custom_srvs/onlineGainModf.h>
#include <controlled_fall/CtrlFall_Strategies.h>
#include <random>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/WrenchStamped.h>
#include <controlled_fall/energyState.h>
#include <custom_msg/energyCState.h>
#include <controlled_fall/stateCtrl.h>

using namespace RigidBodyDynamics;
using namespace Eigen;
using ecl::CubicSpline;
using ecl::CubicPolynomial;

struct cub_traj
{
    double _ini_time, _end_time;
    double _iniQ, _endQ;
    CubicSpline cubic;
};

struct cub_cart_traj
{
    std::vector<double> t_vec;
    std::vector<Vector3d> pos_vec;
    CubicSpline cart_cubic;
    CubicPolynomial cart_poly;
};

struct endEff
{
    std::string lnk_name;
    unsigned int body_ID;
    Vector3d pos_ref;
    Matrix3d ort_ref;
    std::vector<unsigned int> Ort_ind_ctrl;
};


class controlled_fall_mod
{
private:
    // Nodel handle
    ros::NodeHandle n;

    // Subscribers
    ros::Subscriber sub1, sub2, sub3, sub4, sub5;

    // Publishers
    ros::Publisher larm_1, larm_2, larm_3, larm_4, larm_5, larm_6, larm_7,
            rarm_1, rarm_2, rarm_3, rarm_4, rarm_5, rarm_6, rarm_7,
            lleg_1, lleg_2, lleg_3, lleg_4, lleg_5, lleg_6,
            rleg_1, rleg_2, rleg_3, rleg_4, rleg_5, rleg_6,
            torso_1, torso_2, torso_3, neck_1, neck_2, pub_energy;

    ros::Publisher cg_velZ, l_sole_accZ, pub_ctrl_state;

    // Services
    ros::ServiceClient pause_Sim;
    ros::ServiceServer Cfall_service;
    ros::ServiceServer Modify_Gain;
    ros::ServiceServer CtrlStrategy_Server;

    // Sensor msgs
    sensor_msgs::JointState sen_jnt;
    gazebo_msgs::ModelStates sen_baseSt;
    sensor_msgs::Imu sen_IMU;
    geometry_msgs::WrenchStamped sen_Lwrist, sen_Rwrist;

    Model rob_mod;
    Robot_Model *robot1 = NULL;
    cub_traj *wman_cub, *wman_hcub;
    cub_cart_traj *wman_cart_cub, *wman_leg_cub;

    std::string rob_chain[31];
    double dt,t1,t2,rob_mass;
    double ini_time, final_time, current_time, spline_dt;
    double poly_a, poly_b, poly_c;
    double ke,pe,te,Kp,Kd;
    double res_LHforce, res_RHforce;
    unsigned int execute_pose, prev_Ind, n_endEff,
                 act_eshaping, act_effctrl, act_impellip;

    bool homing_pose, cntrlF_pose, gen_traj;

    std::map<std::string, double> jnt_angs;
    std::map<std::string, double> jnt_vels;

    VectorXd Q, Qd, Qdd, Q_comp, Q_ini, Q_cur, delta_q, Ref_pose, Ref_hpose, pRef_pose;
    VectorXd Q_sense, Qd_sense, Qdd_sense, Qd_prev, IMU_sense, j_Ulimit, j_Llimit;
    Vector3d robCOM, CoG_vel, CoG_vel_dt, CoG_Acc, Lh_des, Lleg_ref, Lleg_cur;
    Matrix3d Lh_ort_des, Base_Ort_Mat;

    std::vector<Vector3d> pend_rdat;
    std::vector<Vector3d> eff_MaxPos;
    VectorXd pend_state;
    std::vector<double> traj_t;

    double umax, u_dt, Keff, Kellip, qd_limit, K;
    double len_torso, len_upperArm, len_lowerArm,rarm_len, larm_len;
    Vector3d nVec, eff_des_vel, vel_limit;

    //controlled_fall::energyState energyData;
    custom_msg::energyCState energyData;
    controlled_fall::stateCtrl ctrlStateData;

    std::vector<endEff> endEff_cData;


public:
    bool readSim = false;
    bool eff_posref_set = false;

    unsigned int count, traj_count, resCF;

    Vector2d d_impF;

    controlled_fall_mod(Model model0);

    ~controlled_fall_mod();

    bool cfall_call(custom_srvs::InitCtrlFall::Request &req,
                    custom_srvs::InitCtrlFall::Response &res);

    bool gain_call(custom_srvs::onlineGainModf::Request &req,
                   custom_srvs::onlineGainModf::Response &res);

    bool strategy_call(controlled_fall::CtrlFall_Strategies::Request &req,
                       controlled_fall::CtrlFall_Strategies::Response &res);

    void read_ParamFile(const char *filename);

    void init_Param();

    void init_Subs();

    void init_Pubs();

    void init_Srvs();

    void Init();

    void start_block(const char* block_name);

    void end_block(const char* block_name);

    void print_Vec(const char* filename,
                   const VectorXd &vec);

    void jnt_lmtCheck(VectorXd &_qVal);

    void readData_file(const char *filename, const unsigned int &dat_size, const char *VarName);

    void actJoints_Callback(const sensor_msgs::JointState &msg_Ajnt);

    void baseJoints_Callback(const gazebo_msgs::ModelStates &msg_Bjnt);

    void IMU_Callback(const sensor_msgs::Imu &msg_Imu);

    void ft_Lwrist_Callback(const geometry_msgs::WrenchStamped &msg_ft_Lw);

    void ft_Rwrist_Callback(const geometry_msgs::WrenchStamped &msg_ft_Rw);

    void UpdateSim_timestep();

    double signVal(const double &val);

    void pub_control_state(const double &comp_time);

    void compute_fTime(VectorXd &q_desired, VectorXd &q_initial);

    double polynomial_interpolation(double value_f, double time, double t_f);

    void Extract_data();

    void gen_cubic_joint(const double &ini_Time, const double &end_Time, const VectorXd &iniQ, const VectorXd &endQ,
                   const char *pName);

    void gen_cubic_joint_via(const std::vector<double> &_t_vec, const std::vector<VectorXd> &_pos_vec, const char *pName);

    void gen_cubic_cart(const std::vector<double> &_t_vec, const std::vector<Vector3d> &_pos_vec, const char *pName);

    void update_cubic();

    void get_traj(const double &_dt, const char *pName, VectorXd &_delta_q);

    void sel_Ort(std::vector<unsigned int> &eff_Ort, const Vector3d &Ort_seq);

    void compute_capPoint(Vector3d &cap_point);

    void control_endEff(MatrixXd &_Jeff, MatrixXd &_pi_Jeff, VectorXd &des_endEff_vel, VectorXd &qd_endEff);

    void control_legs(MatrixXd &_Jleg, MatrixXd &_pi_Jeff, VectorXd &qd_endEff);

    void joint_control_leg(VectorXd &_qd_leg);

    void grad_impF(const double &impF_inst, const VectorXd &endEff_vel, const double &e, const VectorXd &normVec,
                   VectorXd &gradVec);

    void control_impEff(VectorXd &qd_impEff);

    void pose_sel();

    void compute_qd();

    void pub_jntVal();

    bool pose_check();


    void max_endEffPos();

    void energy_shaping_CG(const VectorXd &q_inst, const VectorXd &qd_inst, const Vector3d &cg_inst,
                           VectorXd &q_update);

    void CG_ctrl(const MatrixXd &_Jcog_p, const Vector3d &_waist_vel, VectorXd &qd_cog_ref);

    void TIP_dynamics(const Vector3d &x_inst, const double &ctrl_u, Vector3d &xd_inst, double &rd);

    void control_input(const Vector3d &x_inst, const double &mass_pend, const double &rd,
                       const double &umax, double &ctrl_u);

    void endEff_desPos(const Vector3d &waist_cur, const Vector3d &endEff_cur, const unsigned int &eff_ID,
                       Vector3d &endEff_tgt, Vector3d &vel_cmd);

    void endEff_OrtCtrl();
    void endEff_PosRef(const std::string &link_name, Vector3d &Pos_ref);
};
#endif
