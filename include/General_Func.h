//
// Created by rajesh on 15/11/17.
//

#ifndef CONTROLLED_FALL_GENERAL_FUNC_H
#define CONTROLLED_FALL_GENERAL_FUNC_H
#include <iostream>
#include <fstream>
#include <string>
#include <Eigen/Dense>
#include <Eigen/Core>
#include <Eigen/src/Core/DenseBase.h>
#include <Eigen/Geometry>

using namespace Eigen;

class General_Func
{
private:

public:
    void read_ParamFile(const char *filename, std::vector<double> &_param_vec);
    void read_File2Mat(const char *filename, MatrixXd &_param_Mat);
    void start_block(const char* block_name);
    void end_block(const char* block_name);
    void print_Vec(const char* filename,
                   const VectorXd &vec);
    void readData_file(const char *filename, const unsigned int &dat_size, const char *VarName);
    double signVal(const double &val);
    Matrix3d Get_rotMat(const double &_ang, const char* _axis);
    double Get_planarAngle(const Vector3d &_V1, const Vector3d &_V2, const Vector3d &_Vn, const double &_plane);

};

#endif //CONTROLLED_FALL_GENERAL_FUNC_H
