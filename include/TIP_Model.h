//
// Created by rajesh on 15/11/17.
//

#ifndef CONTROLLED_FALL_TIP_MODEL_H
#define CONTROLLED_FALL_TIP_MODEL_H

#include <iostream>
#include <fstream>
#include <string>
#include <Eigen/Dense>
#include <Eigen/Core>
#include <Eigen/src/Core/DenseBase.h>
#include <Eigen/Geometry>
#include <General_Func.h>

using namespace Eigen;

class TIP_Model
{
private:
       Vector3d x_inst;

       double u_dt, ini_time, current_time;

       General_Func gen_func;
public:
    TIP_Model();
    ~TIP_Model();
    void update_state(const Vector3d &_x_inst);

    void TIP_dynamics(const double &ctrl_u, const unsigned int &_resCF,
                      Vector3d &xd_inst, double &rd);

    void control_input(const Vector3d &x_inst, const double &mass_pend, const double &rd, const double &umax,
                       const unsigned int &_resCF, const double &_ini_time, double &ctrl_u);
};

#endif //CONTROLLED_FALL_TIP_MODEL_H
