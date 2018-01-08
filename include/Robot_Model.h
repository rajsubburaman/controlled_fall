//
// Created by rajesh on 27/01/17.
//

#ifndef _ROBOT_MODEL_H
#define _ROBOT_MODEL_H

#include <iostream>
#include <string>
#include <rbdl/rbdl.h>
#include <rbdl/Model.h>
#include <Eigen/Dense>
#include <Eigen/Core>
#include <tf/tf.h>
#include <Eigen/src/Core/DenseBase.h>

using namespace RigidBodyDynamics;
using namespace Eigen;

class Robot_Model {
private:
    Model Robot1;
    VectorXd q_ref, qd_ref, qdd_ref, tau_ref, j_Ulimit, j_Llimit;

public:
    Robot_Model(Model &model0, const VectorXd &q0, const VectorXd &qd0);

    ~Robot_Model();

    void GetLimits(const char *filename,VectorXd &Ll,VectorXd &Ul);

    void jnt_lmtCheck(VectorXd &_qVal);

    void eucl_distance(const Vector3d &V1, const Vector3d &V2, double &dist);

    int Sign(const double &x);

    void construct_plane(const Vector3d &p1, const Vector3d &p2, const Vector3d &p3, Vector4d &coeff_vec);

    double plane_dist(const Vector4d &_plane_coeff, const Vector3d &_pt);

    void plane_proj_pt(const Vector4d &_coeff_vec, const Vector3d &ini_pos, Vector3d &proj_pos);

    void Planar_angleWN(const Vector3d &v1, const Vector3d &v2, const unsigned int &plane,
                                     double &Angle);

    void Planar_angle(const Vector3d &v1, const Vector3d &v2, const Vector3d &vn,
                      const unsigned int &plane, double &Angle);

    void BodySpatialJacobian_Base(Model &model, const Math::VectorNd &Q, unsigned int body_id,
                                  Math::MatrixNd &G, bool update_kinematics);

    std::vector<unsigned int> Extract_indices(const VectorXd &Ang_vec,
                                              const double &cutoff, const char *RelOp);

    VectorXd filter_qd(const VectorXd &qd_vec, const double &cutoff, const char *RelOp);

    MatrixXd act_joint_sel();

    void GetTau(const VectorXd &q0, const VectorXd &qd0, const VectorXd &qdd0,
                const std::vector<unsigned int> &_bodyID, VectorXd &tau0);

    void Get_COG(const VectorXd &q0, const VectorXd &qd0, double &_tot_mass, Vector3d &_CoM);

    void Get_RPY(const Matrix3d &Ort_Mat, Vector3d &eul_ang);

    void Get_Quat(const Matrix3d &Ort_Mat, Vector4d &quat_val);

    void Quat_Eul(const Vector4d &Quat, Vector3d &Eul);

    void Axis_ang_Mat(const Vector3d &_axisV, const double &_angle, Matrix3d &_ortMat);

    void Get_Ort_err(const Matrix3d &_cur_Ort, const Matrix3d &_des_Ort, Vector3d &_ort_err);

    void Get_COG_Velocity(const VectorXd &q0, const VectorXd &qd0, Vector3d &_cogVel);

    void Get_Quat_AngVel(const Vector4d &_quat_dt, const Vector4d &_quat_t, const double &_dt,
                                      Vector3d &_ang_Vel);

    void Get_COG_Jacobian(const VectorXd &q0, MatrixXd &_G);

    void Get_NullSpace(const VectorXd &q0, const std::vector<unsigned int> &_fxd_body_ID, const std::vector<unsigned int> &_torso_Ort_ind,
                       const bool &CoG_ctrl, MatrixXd &_null_space);

    void Get_Jacob_NullSpace(const VectorXd &_q0, const MatrixXd &_Jns, MatrixXd &_Ns);

    void Get_pseudo_footCOG(const std::vector<unsigned int> &Ort_ind, const VectorXd &q0, MatrixXd &_Jc, MatrixXd &_pGF);

    void Get_hand_cpts(const char *h_name, std::vector<unsigned int> &h_cpts);

    void Get_hand_crad(const VectorXd &_q0, std::vector<double> &_h_crad);

    void Get_body_cpts(std::vector<unsigned int> &b_cpts);

    void compute_capPoint(const Vector3d &CoG_vel,const double &rob_ht, Vector3d &cap_point);

    Matrix3d Get_des_Orientation(const Matrix3d &cur_Ort, const Vector3d &rpy);

    MatrixXd Get_pseudoInverse(const MatrixXd &Jmat);

    void Plane_dist(const MatrixXd &_p1, const MatrixXd &_p2, const Vector3d &pt, double &pdist, Vector3d &Proj_pt);

    MatrixXd Get_SupPolygon(const VectorXd &_q0, const char *_supPolygon);

    bool supPolyg_filter(const MatrixXd &rob_supPolyg, const Vector3d &query_pt);
};

#endif