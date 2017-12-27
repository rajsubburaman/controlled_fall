//
// Created by rajesh on 15/11/17.
//

#include <TIP_Model.h>

TIP_Model::TIP_Model()
{
  x_inst.setZero(3);
}

TIP_Model::~TIP_Model()
{

}

void TIP_Model::update_state(const Vector3d &_x_inst)
{
    x_inst = _x_inst;
}

void TIP_Model::TIP_dynamics(const double &ctrl_u, const unsigned int &_resCF,
                             Vector3d &xd_inst, double &rd)
{

    double r,g,col,col_v;
    r = x_inst(2);
    g = 9.8;
    Vector3d xdd(0,0,0);

    if((_resCF!=1))
    {
        col = 1/r*(g*sin(M_PI-x_inst(1))-2*ctrl_u*x_inst(0));
        col_v = x_inst(0);
    }
    else
    {
        col = 0;
        col_v = 0;
    }
    if((_resCF==1)&&(abs(x_inst(1))>1.48))
    {
        col = 1/r*(g*sin(M_PI-x_inst(1))-2*ctrl_u*x_inst(0));
        col_v = x_inst(0);
    }


    xdd(0) = (1/r)*(g*sin(M_PI-x_inst(1))-2*ctrl_u*x_inst(0))-col;
    xdd(1) = x_inst(0)-col_v;
    xdd(2) = ctrl_u;
    rd = ctrl_u;
    xd_inst = xdd;
}

void TIP_Model::control_input(const Vector3d &_x_inst, const double &mass_pend, const double &rd, const double &umax,
                              const unsigned int &_resCF, const double &_ini_time, double &ctrl_u)
{
    double r, g, A, B, K, E_tilda;
    double acc_u;
    Vector2d comp_input(0.0,0.0);
    x_inst = _x_inst;
    r = x_inst(2);
    std::cout<<"x_inst: "<<x_inst.transpose()<<std::endl;
    g = -9.8;
    A = 2*mass_pend*r*x_inst(0)*g*sin(M_PI-x_inst(1));

    B = mass_pend*r*pow(x_inst(0),2.0) + mass_pend*g*cos(M_PI-x_inst(1));
    K = 0.05;
    E_tilda = (0.5*mass_pend*pow(x_inst(2),2.0)*pow(x_inst(0),2.0) + (0.5*mass_pend*pow(rd,2.0)) - (mass_pend*g*x_inst(2)*cos(M_PI-x_inst(1))));

    if((_resCF!=1))
    {
        ctrl_u = 0;
    }
    else
    {
        if(ini_time==0)
            ini_time = _ini_time;

        current_time = _ini_time - ini_time;
        ctrl_u = ((K * B * E_tilda) + (A / B));
        if (abs(ctrl_u) > umax)
            ctrl_u = gen_func.signVal(ctrl_u) * umax;
        //acc_u = (ctrl_u-u_dt)/dt;
        //if(abs(acc_u)>9)
        //  ctrl_u = u_dt + acc_u*dt;
        std::cout<<"control input velocity: "<<ctrl_u<<std::endl;
        std::cout<<"control input acceleration:"<<acc_u<<std::endl;
        std::cout<<"ini_time: "<<_ini_time<<std::endl;
        std::cout<<"current_time: "<<current_time<<std::endl;
        u_dt = ctrl_u;

        comp_input(0) = ctrl_u;

        ctrl_u = ctrl_u*((-1.2*current_time)/(-1.2-current_time+1));
        std::cout<<"control input velocity: "<<ctrl_u<<std::endl;
        comp_input(1) = ctrl_u;
    }
    if((_resCF==1)&&(abs(x_inst(1))>1.3))
        ctrl_u = 0;

    //print_Vec("energy_shaping_ctrlU.txt",comp_input);
}