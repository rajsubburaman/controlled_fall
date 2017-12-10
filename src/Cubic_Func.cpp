//
// Created by rajesh on 15/11/17.
//
#define Max_Vel         0.5 // maximum joint velocity [rad/s]
#define Min_Texe        5.0 // minimum execution time for homing [sec]


#define DEG2RAD    (M_PI/180.0)
#include <Cubic_Func.h>

Cubic_Func::Cubic_Func(const unsigned int &_jnt_size, const unsigned int &_cart_size)
{
    joint_size = _jnt_size;
    cart_size = _cart_size;
    poly_a = 20.0; poly_b = -30.0; poly_c = 12.0;

    wman_cub = new cub_joint_traj[joint_size];

    wman_cog_cub = new cub_cart_traj[3];
    wman_Lleg_cub = new cub_cart_traj[3];
    wman_Rleg_cub = new cub_cart_traj[3];
    wman_Lhand_cub = new cub_cart_traj[3];
    wman_Rhand_cub = new cub_cart_traj[3];
}

Cubic_Func::~Cubic_Func()
{

}

void Cubic_Func::compute_fTime(VectorXd &q_desired, VectorXd &q_initial, double &final_time)
{
    VectorXd q_disp = VectorXd::Zero(q_desired.size());
    q_disp = q_desired - q_initial;
    double _max, _min;
    _max = q_disp.maxCoeff();
    _min = q_disp.minCoeff();
    double q_max_disp, q_min_disp;
    //considering negative values
    if ( std::fabs( _max ) > std::fabs( _min ) )
    {
        q_max_disp = std::fabs( _max);
    }
    else
    {
        q_max_disp = std::fabs( _min );
    }
    double tmp_fin_time;
    tmp_fin_time = q_max_disp/Max_Vel;

    if ( Min_Texe < tmp_fin_time)
        final_time = tmp_fin_time;
    else
        final_time = Min_Texe;

    std::cout<<"Final time: "<<final_time<<std::endl;
}

double Cubic_Func::polynomial_interpolation(double value_f, double time, double t_f)
{
    return (poly_a*value_f/(2.0*pow(t_f,3))*pow(time,3) + (poly_b*value_f)/(2.0*pow(t_f,4))*pow(time,4) + (poly_c*value_f)/(2.0*pow(t_f,5))*pow(time,5));

}

void Cubic_Func::gen_cubic_joint_via(const std::vector<double> &_t_vec, const std::vector<VectorXd> &_pos_vec)
{
    ecl::Array<double> t_set(_t_vec.size());
    ecl::Array<double> y_set(_t_vec.size());
    unsigned int dof = _pos_vec[0].size();

    for(unsigned int j=0; j<_t_vec.size(); j++)
    {
        t_set[j] = _t_vec[j];
    }

    for(unsigned int i=0; i<dof-6; i++)
    {
        for(unsigned int j=0; j<_t_vec.size(); j++)
        {
            y_set[j] = _pos_vec[j](i+6);
        }
            wman_cub[i]._ini_time = _t_vec[0];
            wman_cub[i]._end_time = _t_vec[_t_vec.size()-1];
            wman_cub[i]._iniQ = _pos_vec[0](i);
            wman_cub[i]._endQ = _pos_vec[_t_vec.size()-1](i);
            wman_cub[i].cubic = CubicSpline::Natural(t_set,y_set);
    }
}

void Cubic_Func::gen_cubic_cart_via(const std::vector<double> &_t_vec, const std::vector<Vector3d> &_pos_vec,
                                const std::string &_pName)
{
    std::cout<<"Cubic trajectory generated for: "<<_pName<<std::endl;
    std::string pName = _pName;
    unsigned int nP = _t_vec.size();
    ecl::Array<double> t_set(nP);
    ecl::Array<double> y_set(nP);

    t_set << _t_vec[0], _t_vec[1], _t_vec[2];
    for(unsigned int i=0; i<3; i++)
    {
        y_set << _pos_vec[0](i),_pos_vec[1](i),_pos_vec[2](i);
        if(_pName=="cog")
        {
            wman_cog_cub[i].cart_cubic = CubicSpline::Natural(t_set,y_set);
            std::cout<<wman_cog_cub[i].cart_cubic(0.1)<<std::endl;
        }
        else if(_pName=="l_sole")
        {
            wman_Lleg_cub[i].cart_cubic = CubicSpline::ContinuousDerivatives(t_set,y_set,1.0,0);
            //wman_Lleg_cub[i].cart_cubic = CubicSpline::Natural(t_set,y_set);
            std::cout<<wman_Lleg_cub[i].cart_cubic(0.1)<<std::endl;
        }
        else if(_pName=="LSoftHand")
        {
            wman_Lhand_cub[i].cart_cubic = CubicSpline::Natural(t_set,y_set);
            std::cout<<wman_Lhand_cub[i].cart_cubic(0.1)<<std::endl;
        }
        else if(_pName=="r_sole")
        {
            wman_Rleg_cub[i].cart_cubic = CubicSpline::ContinuousDerivatives(t_set,y_set,0.5,0);
            //wman_Rleg_cub[i].cart_cubic = CubicSpline::Natural(t_set,y_set);
            std::cout<<wman_Rleg_cub[i].cart_cubic(0.1)<<std::endl;
        }
        else if(_pName=="RSoftHand")
        {
            wman_Rhand_cub[i].cart_cubic = CubicSpline::Natural(t_set,y_set);
            std::cout<<wman_Rhand_cub[i].cart_cubic(0.1)<<std::endl;
        }
        else
        {
            std::cout<<"No valid chain chosen !!!"<<std::endl;
        }
    }
}

void Cubic_Func::get_joint_traj(const double &_dt, const char *pName, VectorXd &_delta_q, VectorXd &_delta_qd)
{
    unsigned int dof = _delta_q.size();
    for (unsigned int j=0; j<dof-6; j++)
       {
            _delta_q(j+6) = wman_cub[j].cubic(_dt);
            _delta_qd(j+6) = wman_cub[j].cubic.derivative(_dt);
       }
    std::cout<<"Enters generate trajectory !"<<std::endl;
}

void Cubic_Func::get_cart_traj(const double &_dt, const std::string &_pName, Vector3d &_Xpos, Vector3d &Xd_pos)
{
    for(unsigned int i=0; i<3; i++)
    {
        if(_pName=="cog")
        {
            _Xpos(i) = wman_cog_cub[i].cart_cubic(_dt);
            Xd_pos(i) = wman_cog_cub[i].cart_cubic.derivative(_dt);
        }
        else if(_pName=="l_sole")
        {
            _Xpos(i) = wman_Lleg_cub[i].cart_cubic(_dt);
            Xd_pos(i) = wman_Lleg_cub[i].cart_cubic.derivative(_dt);
        }
        else if(_pName=="r_sole")
        {
            _Xpos(i) = wman_Rleg_cub[i].cart_cubic(_dt);
            Xd_pos(i) = wman_Rleg_cub[i].cart_cubic.derivative(_dt);
        }
        else if(_pName=="LSoftHand")
        {
            _Xpos(i) = wman_Lhand_cub[i].cart_cubic(_dt);
            Xd_pos(i) = wman_Lhand_cub[i].cart_cubic.derivative(_dt);
        }
        else if(_pName=="RSoftHand")
        {
            _Xpos(i) = wman_Rhand_cub[i].cart_cubic(_dt);
            Xd_pos(i) = wman_Rhand_cub[i].cart_cubic.derivative(_dt);
        }
        else
        {
            std::cout<<"No trajectory found for the requested chain !!!"<<std::endl;
        }
    }
}