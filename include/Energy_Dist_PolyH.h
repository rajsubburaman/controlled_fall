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
    std::vector<unsigned int> Ort_ind_ctrl;
    std::vector<Matrix3d> des_Ort;
    std::vector<Vector3d> eff_MaxPos;
    std::vector<Vector3d> pos_ref;
    std::vector<Vector3d> eff_prevPos;
    std::vector<double> h_crad;
    double Kp, Kd, traj_time;
    unsigned int traj_count;
    unsigned int n_endEff, primary_refID;
    Vector3d primary_ref;
    Vector3d plane_ref;
    bool freeze_posref;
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
    double larm_len, rarm_len;
    bool eff_posref_set, update_edp, edp_gen_traj;
    unsigned int edp_traj_count;

    energy_dist *edp_dat;



public:
    Energy_Dist_PolyH(Model &_model0, const VectorXd &q0, const VectorXd &qd0);

    ~Energy_Dist_PolyH();

    void Q_update(const VectorXd &q_inst, const VectorXd &qd_inst);

    void energy_dist_init(const double &n_endEff,
                          const std::vector<unsigned int> &_fxd_body,
                          const std::vector<unsigned int> &_mv_body,
                          const std::vector<double> &_h_crad,
                          const double &_traj_time, const double &_Kp, const double &_Kd,
                          const unsigned int &_primary_refID, const Vector3d &_plane_ref);

    void edist_traj_gen();

    void edist_pose_err(const Vector3d &_Mh_des, const Vector3d &_Mh_des_vel, VectorXd &_pose_err, VectorXd &_vel_err);

    void edist_control(const double &_Kp, const double &_Kd, const double &_dt, bool &stop_ctrl,
                               VectorXd &_qd_step);

    void edist_init_ctrl_struct();

    void edist_update_ctrl_struct(bool &_eff_posref_set);

    void proj_cPts(const unsigned int &_effID, const Vector3d &_hpos_ref, Vector3d &_normV, double &_angle);

    void control_endEff(const double &_step_time, const double &_current_time, VectorXd &_qd_endEff);

    void nullspace_qd(const MatrixXd &_Jeff, const MatrixXd &_Kgain, const MatrixXd &_Dgain,
                      const VectorXd &_pos_err, const VectorXd &_vel_err,
                      VectorXd &_qd);

    void endEff_desPos(const Vector3d &waist_cur, const std::vector<Vector3d> &endEff_cur, const unsigned int &eff_ID,
                       std::vector<Vector3d> &endEff_tgt, std::vector<Vector3d> &vel_cmd);

    void sel_Ort(std::vector<unsigned int> &_Ort_ctrl, Vector3i &_Ort_seq);

    void endEff_OrtCtrl(std::vector<unsigned int> &_bodyID, std::vector<Matrix3d> &_Ort_ref);

    void endEff_PosRef(const Vector3d &_base_ref, const Vector3d &_primary_Cref, const double &_sec_Crad,
                       const unsigned int &_chain_ind, const double &_plane_ref, Vector3d &Pos_ref);

    void endEff_PosRef2(const Vector3d &_base_ref, const Vector3d &_primary_Cref, const double &_sec_Crad,
                        const unsigned int &_chain_ind, const double &_plane_ref, Vector3d &Pos_ref);

    void endEff_Fpolyg(const unsigned int &_chain_ind, const Vector3d &_plane_normal,
                       const double &_angle, const Vector3d & _prime_ref, Vector3d &_pos_ref);

    void max_endEffPos();

};



#endif //CONTROLLED_FALL_ENERGY_DIST_POLYH_H
