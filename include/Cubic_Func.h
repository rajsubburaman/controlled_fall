//
// Created by rajesh on 15/11/17.
//

#ifndef CONTROLLED_FALL_CUBIC_FUNC_H
#define CONTROLLED_FALL_CUBIC_FUNC_H

#include <iostream>
#include <fstream>
#include <string>
#include <Eigen/Dense>
#include <Eigen/Core>
#include <Eigen/src/Core/DenseBase.h>
#include <Eigen/Geometry>
#include <ecl/geometry.hpp>
#include <General_Func.h>

using namespace Eigen;
using ecl::CubicSpline;
using ecl::CubicPolynomial;

struct cub_joint_traj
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


class Cubic_Func
{
private:
       cub_joint_traj *wman_cub;
       cub_cart_traj *wman_cog_cub, *wman_Lleg_cub, *wman_Lhand_cub,*wman_Rleg_cub, *wman_Rhand_cub;
       double poly_a, poly_b, poly_c;
       unsigned int joint_size, cart_size;

public:
    Cubic_Func(const unsigned int &_jnt_size, const unsigned int &_cart_size);
    ~Cubic_Func();
    void compute_fTime(VectorXd &q_desired, VectorXd &q_initial, double &final_time);
    double polynomial_interpolation(double value_f, double time, double t_f);
    void gen_cubic_joint(const double &ini_Time, const double &end_Time, const VectorXd &iniQ, const VectorXd &endQ,
                         const char *pName);
    void gen_cubic_joint_via(const std::vector<double> &_t_vec, const std::vector<VectorXd> &_pos_vec);
    void gen_cubic_cart_via(const std::vector<double> &_t_vec, const std::vector<Vector3d> &_pos_vec, const std::string &_pName);
    void get_joint_traj(const double &_dt, const char *pName, VectorXd &_delta_q, VectorXd &_delta_qd);
    void get_cart_traj(const double &_dt, const std::string &_pName, Vector3d &_Xpos, Vector3d &Xd_pos);
};

#endif //CONTROLLED_FALL_CUBIC_FUNC_H
