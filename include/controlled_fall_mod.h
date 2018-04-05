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
#include <custom_srvs/set_pid.h>
#include <custom_srvs/OptConCall.h>
#include <controlled_fall/CtrlFall_Strategies.h>
#include <random>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/WrenchStamped.h>
#include <gazebo_msgs/SetModelState.h>
#include <controlled_fall/energyState.h>
#include <custom_msg/energyCState.h>
#include <custom_msg/robot_state.h>
#include <custom_msg/tip_cfall.h>
#include <custom_msg/cfallErrData.h>
#include <controlled_fall/stateCtrl.h>
#include <General_Func.h>
#include <TIP_Model.h>
#include <Cubic_Func.h>
#include <Energy_Stepping.h>
#include <Energy_Dist_PolyH.h>




using namespace RigidBodyDynamics;
using namespace Eigen;


struct ESh_Struct
{
    bool enable;
    bool eval, eval_proc;
    unsigned int traj_count;
    double umax, K;
    Vector3d cmd_vel;
    std::vector<unsigned int> torso_Ort;
    std::vector<unsigned int> fxd_body;
    VectorXd qd_ref;
};

struct Step_Struct
{
    bool enable;
    unsigned int traj_count;
    double Kp, Kd, step_time;
    std::vector<unsigned int> fxd_body;
    std::vector<unsigned int> mv_body;
    std::vector<Vector3d> pos_ref;
    Vector3d step_check, max_step;
    VectorXd qd_ref;
};

struct EDP_Struct
{
    bool enable;
    bool initialize;
    bool freeze_pos;
    unsigned int fall_dir;
    unsigned int n_endEff, set_damp, primary_refID;
    double Kp, Kd;
    std::vector<unsigned int> fxdbody_ID;
    std::vector<unsigned int> mvbody_ID;
    std::vector<unsigned int> mvback_ID;
    std::vector<Vector3d> ref_Pos;
    std::vector<unsigned int> Ort_ind_ctrl;
    std::vector<Matrix3d> ort_ref;
    std::vector<double> h_crad;
    Vector4d v_angle;
    Vector3d primary_ref;
    Vector3d plane_ref;
    Vector3d offset_pos;
    VectorXd qd_ref;
};

class controlled_fall_mod
{
private:
    // Nodel handle
    ros::NodeHandle n;

    // Subscribers
    ros::Subscriber sub1, sub_tip;

    // Publishers
    ros::Publisher larm_1, larm_2, larm_3, larm_4, larm_5, larm_6, larm_7,
            rarm_1, rarm_2, rarm_3, rarm_4, rarm_5, rarm_6, rarm_7,
            lleg_1, lleg_2, lleg_3, lleg_4, lleg_5, lleg_6,
            rleg_1, rleg_2, rleg_3, rleg_4, rleg_5, rleg_6,
            torso_1, torso_2, torso_3, neck_1, neck_2, pub_energy;

    ros::Publisher cg_velZ, l_sole_accZ, pub_ctrl_state, pub_cart_err;

    // Services
    ros::ServiceClient pause_Sim, set_pid_client, set_pose_client, call_opt_con;
    ros::ServiceServer Cfall_service;
    ros::ServiceServer Modify_Gain;
    ros::ServiceServer CtrlStrategy_Server;

    Model rob_mod;
    Robot_Model *robot1 = NULL;
    General_Func gen_func;
    TIP_Model *tip_mod = NULL;
    Energy_Stepping *energy_step = NULL;
    Energy_Dist_PolyH *energy_dist = NULL;

    ESh_Struct *esh_struct;
    Step_Struct *step_struct;
    EDP_Struct *edp_struct;

    std::string rob_chain[31];
    double dt,t1,t2,rob_mass, rob_ht;
    double ini_time, current_time;
    double res_LHforce, res_RHforce;
    double umax, u_dt, Keff, Kellip, qd_limit, K;
    double jKp, jKi, jKd;
    double D_ang_th, sh_ang_th;
    double edp_esh_fb_angle;
    bool cg_ctrl_enable;

    std::map<std::string, double> jnt_angs;
    std::map<std::string, double> jnt_vels;

    VectorXd Q, Qd, Qdd, Q_comp, Q_ini, Q_cur, delta_q, Ref_pose, Ref_hpose;
    VectorXd Q_sense, Qd_sense, IMU_sense, j_Ulimit, j_Llimit;
    Vector3d robCOM, CoG_vel, CoG_vel_dt, CoG_Acc, Lh_des, Lleg_ref, Lleg_cur;
    Vector3d nVec, eff_des_vel, vel_limit, edp_fb;
    
    MatrixXd pid_ini, pid_fall;
    
    // optimal contact parameters
    double opt_xpos, opt_energy_inj;
    Vector2d opt_attack_angle, cur_attack_angle;    
    
    VectorXd cart_hand_err, hand_posD, hand_ortD;

    //controlled_fall::energyState energyData;
    custom_msg::energyCState energyData;
    custom_msg::robot_state robState;
    custom_msg::tip_cfall opt_con_param;
    custom_msg::cfallErrData cartC_err;
    controlled_fall::stateCtrl ctrlStateData;

public:
    bool readSim = false;
    bool eff_posref_set = false;
    bool opt_call = false;
    bool opt_con_received = false;
    bool opt_con_stored = false;
    unsigned int count, traj_count, resCF;
    Vector2d d_impF;

    // constructor and destructor
    controlled_fall_mod(Model model0);
    ~controlled_fall_mod();

    // service calls
    bool cfall_call(custom_srvs::InitCtrlFall::Request &req,
                    custom_srvs::InitCtrlFall::Response &res);
    bool gain_call(custom_srvs::onlineGainModf::Request &req,
                   custom_srvs::onlineGainModf::Response &res);
    bool strategy_call(controlled_fall::CtrlFall_Strategies::Request &req,
                       controlled_fall::CtrlFall_Strategies::Response &res);

    // Initializing routines
    void init_Param();
    void init_Subs();
    void init_Pubs();
    void init_Srvs();
    void Init();

    // General functions
    void read_ParamFile(const char *filename);

    // subscriber callback
    void robot_state_Callback(const custom_msg::robot_state &msg_rob_state);
    
    void tip_state_Callback(const custom_msg::tip_cfall &msg_opt_con);

    // publishers
    void pub_control_state(const double &comp_time);

    // robot state
    void UpdateSim_timestep();

    void Extract_data();

    void fall_strategy_exec(VectorXd &q_update);
    
    void stop_ctrl();

    // energy shaping related functions
    void eshaping_TIP_ctrlU();

    void eshaping_ctrl_struct();

    void eshaping_ctrl_update();

    bool eshaping_eval();

    // stepping related functions
    void stepping_input();

    void stepping_ctrl_struct();

    void stepping_ctrl_update();

    void energy_shaping_CG(const VectorXd &q_inst, const VectorXd &qd_inst, const Vector3d &cg_inst,
                           VectorXd &q_update);

    void control_legs(MatrixXd &_Jleg, MatrixXd &_pi_Jeff, VectorXd &qd_endEff);

    void joint_control_leg(VectorXd &_qd_leg);

    // Energy distribution related
    void hand_selection();

    void energy_dist_ctrl_struct();

    void energy_dist_input();

    // General Control related functions
    void compute_qd();

    void update_q(VectorXd &_qd_ref, VectorXd &q_update);

    void pub_jntVal();

    void pid_set_caller(const unsigned int &_bodyID, const unsigned int &_setID);

    void pid_initialize();

};
#endif
