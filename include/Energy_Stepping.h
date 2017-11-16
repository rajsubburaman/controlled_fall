//
// Created by rajesh on 15/11/17.
//

#ifndef CONTROLLED_FALL_ENERGY_STEPPING_H
#define CONTROLLED_FALL_ENERGY_STEPPING_H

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

struct e_shaping
{
    std::vector<unsigned int> fxd_body;
    std::vector<unsigned int> torso_Ort;
    double K;
    Vector3d des_vel;
    VectorXd qd_ref;
};

struct step_edp
{
    std::vector<unsigned int> fxd_body;
    std::vector<unsigned int> mv_body;
    double Kp, Kd, step_time;
    std::vector<Vector3d> pos_ref;
    Matrix3d des_Ort;
};

struct endEff
{
    std::string lnk_name;
    unsigned int body_ID;
    Vector3d pos_ref;
    Matrix3d ort_ref;
    std::vector<unsigned int> Ort_ind_ctrl;
};

class Energy_Stepping
{
private:
    Model robMod_strat;
    Robot_Model *robot_st = NULL;
    General_Func gen_func;
    Cubic_Func *cubic_func = NULL;

    std::vector<Vector3d> eff_MaxPos;
    std::vector<endEff> endEff_cData;
    VectorXd Qs_ref, Qds_ref;
    e_shaping *esh_dat;
    step_edp *step_dat, *edp_dat;

    double larm_len, rarm_len;
    bool eff_posref_set;

public:
    bool update_esh, step_gen_traj;
    unsigned int step_traj_count;

    Energy_Stepping(Model _model0, const VectorXd &q0, const VectorXd &qd0);

    ~Energy_Stepping();

    void Q_update(const VectorXd &q_inst, const VectorXd &qd_inst);

    void eshaping_init(const std::vector<unsigned int> &_fxd_body, const std::vector<unsigned int> &_torso_Ort,
                       const double &_K);

    void eshaping_control(const std::vector<unsigned int> &_fxd_body, const Vector3d &_des_vel,
                          MatrixXd &_Na, VectorXd &_q_update);

    void cart_stepping_init(const std::vector<unsigned int> &_fxd_body, const std::vector<unsigned int> &_mv_body,
                            const std::vector<Vector3d> &_ref_pos, const double &_step_time, const double &_Kp,
                            const double &_Kd);

    void cart_traj_gen();

    void cart_pose_err(const Vector3d &_Ml_des, const Vector3d &_Ml_des_vel, VectorXd &_pose_err, VectorXd &_vel_err);

    void cart_stepping_control(const double &_Kp, const double &_Kd,
                               const double &_dt, VectorXd &_qd_step);

    void joint_traj_gen();

    void joint_stepping_control(const std::vector<unsigned int> &_fxd_body, const std::vector<unsigned int> &_mv_body,
                                const std::vector<Vector3d> &_ref_pos, const double &_step_time, const double &_Kp,
                                const double &_Kd, const double &_dt, const unsigned int &_resCF, VectorXd &_qd_step);


    /*void sel_Ort(std::vector<unsigned int> &eff_Ort, const Vector3d &Ort_seq);

    void control_endEff(const std::vector<unsigned int> &_fxd_body, const std::vector<unsigned int> &_mv_body,
                        const double &_step_time, const double &_Kp, const double &_Kd, const double &_Keff,
                        const double &_current_time, const unsigned int &_resCF, VectorXd &_qd_endEff);

    void CG_ctrl(const MatrixXd &_Jcog_p, const Vector3d &_waist_vel, VectorXd &qd_cog_ref);

    void max_endEffPos();

    void endEff_desPos(const Matrix3d &Base_Ort_Mat, const Vector3d &waist_cur, const Vector3d &endEff_cur,
                       const unsigned int &eff_ID, Vector3d &endEff_tgt, Vector3d &vel_cmd);

    void endEff_OrtCtrl();
    void endEff_PosRef(const std::string &link_name, Vector3d &Pos_ref);*/
};


#endif //CONTROLLED_FALL_ENERGY_STEPPING_H
