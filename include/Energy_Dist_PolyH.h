//
// Created by rajesh on 24/11/17.
//

#ifndef CONTROLLED_FALL_ENERGY_DIST_POLYH_H
#define CONTROLLED_FALL_ENERGY_DIST_POLYH_H

#include <iostream>
#include <fstream>
#include <string>
#include <Eigen/Dense>
#include <Eigen/Core>
#include <Eigen/src/Core/DenseBase.h>
#include <Eigen/Geometry>
#include <ecl/geometry.hpp>
#include <rbdl/addons/urdfreader/urdfreader.h>
#include <General_Func.h>
#include <Cubic_Func.h>
#include <Robot_Model.h>

using namespace RigidBodyDynamics;
using namespace Eigen;

struct energy_dist
{
    std::vector<unsigned int> fxd_body;
    std::vector<unsigned int> mv_body;
    std::vector<unsigned int> mvback_ID;
    std::vector<unsigned int> Ort_ind_ctrl;
    std::vector<Matrix3d> des_Ort;
    std::vector<Vector3d> eff_MaxPos;
    std::vector<Vector3d> bpts_MaxPos;
    std::vector<Vector3d> pos_ref;
    std::vector<Vector3d> bkpos_ref;
    std::vector<Vector3d> eff_prevPos;
    std::vector<Vector3d> bpts_prevPos;
    std::vector<Vector3d> Ctraj_pos_vec;
    std::vector<double> h_crad;
    double Kp, Kd, traj_time, interp_time;
    unsigned int traj_count;
    unsigned int n_endEff, primary_refID, fall_dir;
    Vector3d primary_ref;
    Vector3d plane_ref;
    Vector3d offset_pos;
    Vector3d ort_NormX, ort_NormY;
    Vector3d normV, norm_cmp;
    Vector4d fall_ang, quat_dt, rot_plane_ang;
    std::string polyg_Axis;
    bool freeze_posref;
};

struct optConParam
{
  bool con_param_received;
  double xPos;
  double attack_ang1, attack_ang2;
};

class Energy_Dist_PolyH
{
private:
    Model robMod_edp;
    Robot_Model *robot_edp = NULL;
    General_Func gen_func;
    Cubic_Func *cubic_func = NULL;

    Matrix3d Base_Ort_Mat;
    VectorXd Qe_ref, Qde_ref;
    Vector3d update_stop_ort;
    Vector3d cog_vel_ref;
    Vector4d int_Quat_dt;
    double larm_len, rarm_len;
    bool eff_posref_set, update_edp, edp_gen_traj;
    double f_ang_th, up_ang_th, abs_Xprev_pos;
    double edp_fb_angle;
    unsigned int edp_traj_count;

    energy_dist *edp_dat;
    optConParam *opt_con_struct;
    
    VectorXd Q_chk;


public:
    Energy_Dist_PolyH(Model &_model0, const VectorXd &q0, const VectorXd &qd0);

    ~Energy_Dist_PolyH();

    void Q_update(const VectorXd &q_inst, const VectorXd &qd_inst);

    void energy_dist_init(const double &n_endEff,
                          const std::vector<unsigned int> &_fxd_body,
                          const std::vector<unsigned int> &_mv_body,
                          const std::vector<unsigned int> &_mvback_ID,
                          const std::vector<double> &_h_crad,
                          const double &_traj_time, const double &_Kp, const double &_Kd,
                          const unsigned int &_primary_refID, const Vector3d &_plane_ref,
                          const Vector3d &_offset_pos, const Vector4d &_fall_ang,
                          const unsigned int &_eff_ind);

    void edist_traj_gen();

    void edist_pose_err(const Vector3d &_Mh_des, const Vector3d &_Mh_des_vel, VectorXd &_pose_err, VectorXd &_vel_err);

    void edist_control(const double &_Kp, const double &_Kd, const double &_dt, bool &stop_ctrl,
                               VectorXd &_qd_step);

    void edist_init_ctrl_struct(const unsigned int &_fall_dir, const Vector3d &_cg_pos, const Vector3d &_cg_acc);

    void edist_update_ctrl_struct(bool &_eff_posref_set, bool &_opt_con_recev, const double &_opt_Xpos, const Vector2d &_opt_attack_angles, const Vector3d &_cg_pos, const Vector3d &_cg_acc, double &_edp_fb_angle);

    void proj_cPts(const unsigned int &_effID, const Vector3d &_hpos_ref, Vector3d &_normV, double &_angle);

    void control_endEff(const double &_step_time, const double &_current_time,  VectorXd &_qd_endEff, VectorXd &_cart_err, VectorXd &_hand_pos, VectorXd &_hand_ort);
    
    void control_backPts(const double &_step_time, const double &_current_time,
                                        VectorXd &_qd_backPts);

    void nullspace_qd(const MatrixXd &_Jeff, const MatrixXd &_Kgain, const MatrixXd &_Dgain,
                      const VectorXd &_pos_err, const VectorXd &_vel_err,
                      VectorXd &_qd);

    void endEff_desPos(const Vector3d &waist_cur, const std::vector<Vector3d> &endEff_cur, const unsigned int &eff_ID,
                       const Vector3d &_cg_pos, const Vector3d &_cg_acc,
                       std::vector<Vector3d> &endEff_tgt, std::vector<Vector3d> &vel_cmd);

    void backPts_desPos(const Vector3d &waist_cur, const std::vector<Vector3d> &back_pts_cur,
                                           std::vector<Vector3d> &backPos_tgt, std::vector<Vector3d> &vel_cmd);

    void backPts_PosRef(std::vector<Vector3d> &_backPos_tgt);

    void sel_Ort(std::vector<unsigned int> &_Ort_ctrl, Vector3i &_Ort_seq);

    void endEff_OrtCtrl(const unsigned int &_eff_ID, const unsigned int &_fall_dir, std::vector<unsigned int> &_bodyID, std::vector<Matrix3d> &_Ort_ref);

    void endEff_PosRef(const Vector3d &_base_ref, const Vector3d &_primary_Cref, const double &_sec_Crad,
                       const unsigned int &_chain_ind, const double &_plane_ref, Vector3d &Pos_ref);

    void endEff_PosRef2(const Vector3d &_base_ref, const Vector3d &_primary_Cref, const double &_sec_Crad,
                        const unsigned int &_chain_ind, const double &_plane_ref, Vector3d &Pos_ref);

    void endEff_PosRefX(const unsigned int &_eff_ID, const Vector3d &_base_ref, const Vector3d &_primary_Cref,
                        const Vector3d &_cg_pos, const Vector3d &_cg_acc,
                        const double &_sec_Crad, const unsigned int &_chain_ind,
                        const double &_plane_ref, Vector3d &Pos_ref);
    
    void endEff_PosRefB(const unsigned int &_eff_ID, const Vector3d &_base_ref,
                                       const Vector3d &_primary_Cref, const double &_sec_Crad,
                                       const unsigned int &_chain_ind, const double &_plane_ref, Vector3d &Pos_ref);

    void endEff_PosRefY(const Vector3d &_base_ref, const Vector3d &_primary_Cref, const double &_sec_Crad,
                        const unsigned int &_chain_ind, const double &_plane_ref, Vector3d &Pos_ref);

    void endEff_Fpolyg(const unsigned int &_eff_ID, const unsigned int &_chain_ind, const Vector3d &_plane_normal,
                       const double &_angle, const Vector3d & _prime_ref, Vector3d &_pos_ref);

    void endEff_Fpolyg2(const unsigned int &_eff_ID, const unsigned int &_chain_ind, const Vector3d &_plane_normal,
                       const double &_angle, const Vector3d & _prime_ref, Vector3d &_pos_ref);

    bool offset_PCon(const Vector3d &_base_ref, const Vector3d &_cog_vel);

    bool offset_PCon2(const Vector3d &_base_ref, const Vector3d &_cog_vel, const Vector3d &_sec_Con,
                      Vector3d &_prim_Con);
    
    void rot_UBody_polyg(const Vector3d &_base_ref);

    void roll_prev_con(const Vector3d &_cg_pos, const Vector3d &_cg_acc, const Vector3d &_cur_hpos,
                       const Vector3d &_primary_Cref, double &_absX_hpos);

    void rot_planeCon(const double &_angle, const Vector3d &_base_ref, const char* _axis);

    void max_endEffPos();
    
    // for spline generators
    
    void edist_cart_traj_gen(const Vector3d &_pos_ref, const Vector3d &_pos_cur, const double &_cur_time);
    
    void edist_ort_traj_gen(const Matrix3d &_ini_Rot, const Matrix3d &_des_Rot, const double &_cur_time);
    
    void edist_traj_int(const double &_cur_time, std::vector<Vector3d> &_int_pos, std::vector<Vector3d> &_int_vel, Matrix3d &_int_Rot);
    
};
#endif //CONTROLLED_FALL_ENERGY_DIST_POLYH_H
