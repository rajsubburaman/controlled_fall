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

    wman_Lleg_Qcub = new cub_quat_traj[1];
    wman_Rleg_Qcub = new cub_quat_traj[1];
    wman_Lhand_Qcub = new cub_quat_traj[1];
    wman_Rhand_Qcub = new cub_quat_traj[1];

    /*SplinesLoad::QuinticSpline qspline;
    SplinesLoad::PchipSpline pc_spline;
    SplinesLoad::CubicSpline cub_spline;
    SplinesLoad::BesselSpline b_spline;
    double x[] = {0, 0.125, 0.25};
    double y[] = {0, 0.2, 0.0};
    ecl::CubicSpline ecl_cont_spline;
    ecl::Array<double> t_set(3);
    ecl::Array<double> y_set(3);
    t_set << x[0],x[1],x[2];
    y_set << y[0],y[1],y[2];

    ecl_cont_spline = ecl::CubicSpline::Natural(t_set,y_set);
    //qspline.build(x,y,3);
    pc_spline.build(x,y,3);
    //cub_spline.build(x,y,3);
    //b_spline.build(x,y,3);


    for(unsigned int k=0; k<(x[2]/0.001); k++)
    {
        double dx = (k+1)*0.001;
        //std::cout<<k<<" "<<qspline(dx)<<" "<<qspline.D(dx)<<" "<<qspline.DD(dx)<<std::endl;
        std::cout<<k<<" "<<"pc_spline: "<<pc_spline(dx)<<" "<<pc_spline.D(dx)<<" "<<pc_spline.DD(dx)<<std::endl;
        //std::cout<<k<<" "<<cub_spline(dx)<<" "<<cub_spline.D(dx)<<" "<<cub_spline.DD(dx)<<std::endl;
        //std::cout<<k<<" "<<b_spline(dx)<<" "<<b_spline.D(dx)<<" "<<b_spline.DD(dx)<<std::endl;
        std::cout<<k<<" "<<"ecl_spline: "<<ecl_cont_spline(dx)<<" "<<ecl_cont_spline.derivative(dx)<<" "<<ecl_cont_spline.dderivative(dx)<<std::endl;
    }
    std::cout<<"qspline complete!!!"<<std::endl;*/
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
            wman_cub[i].cubic = ecl::CubicSpline::Natural(t_set,y_set);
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
            wman_cog_cub[i].cart_cubic = ecl::CubicSpline::Natural(t_set,y_set);
            std::cout<<wman_cog_cub[i].cart_cubic(0.1)<<std::endl;
        }
        else if(_pName=="l_sole")
        {
            //wman_Lleg_cub[i].cart_cubic = ecl::CubicSpline::Natural(t_set,y_set,1.0,0);
            wman_Lleg_cub[i].cart_cubic = ecl::CubicSpline::Natural(t_set,y_set);
            std::cout<<wman_Lleg_cub[i].cart_cubic(0.1)<<std::endl;
        }
        else if(_pName=="LSoftHand")
        {
            wman_Lhand_cub[i].cart_cubic = ecl::CubicSpline::Natural(t_set,y_set);
            std::cout<<wman_Lhand_cub[i].cart_cubic(0.1)<<std::endl;
        }
        else if(_pName=="r_sole")
        {
            //wman_Rleg_cub[i].cart_cubic = ecl::CubicSpline::ContinuousDerivatives(t_set,y_set,0.5,0);
            wman_Rleg_cub[i].cart_cubic = ecl::CubicSpline::Natural(t_set,y_set);
            std::cout<<wman_Rleg_cub[i].cart_cubic(0.1)<<std::endl;
        }
        else if(_pName=="RSoftHand")
        {
            wman_Rhand_cub[i].cart_cubic = ecl::CubicSpline::Natural(t_set,y_set);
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

void Cubic_Func::quat_spline_init(const std::string &_pName, const Matrix3d &_ini_Rot, const Matrix3d &_des_Rot,
                                  const Vector2d &_t_int)
{
    double tr = 0.0, Phi = 0.0;
    tr = (_ini_Rot.transpose()*_des_Rot).trace();

    Vector3d angV(0.0,0.0,0.0), angA(0.0,0.0,0.0), Shi_vec(0.0,0.0,0.0);
    Vector4d q1(0.0,0.0,0.0,0.0), t_vec(1.0,0.0,0.0,0.0);
    Vector4d a1(0.0,0.0,0.0,0.0), b1(0.0,0.0,0.0,0.0), c1(0.0,0.0,0.0,0.0);
    Matrix3d Shi;
    Matrix4d Smat;
    Smat = Matrix4d::Identity(4,4);
    Shi.setZero();
    std::cout<<"tr: "<<tr<<std::endl;
    Phi = (tr-1)/2;
    Shi = (_ini_Rot.transpose()*_des_Rot) - (_des_Rot.transpose()*_ini_Rot);
    Shi_vec << -1*Shi(1,2), Shi(0,2), -1*Shi(0,1);
    std::cout<<"Phi: "<<Phi<<std::endl;
    std::cout<<"Shi: "<<Shi<<std::endl;
    std::cout<<"Shi_vec: "<<Shi_vec.transpose()<<std::endl;
    q1(0) = std::sqrt((1+Phi)/2);
    q1.tail(3) = (Shi_vec/Shi_vec.norm())*(std::sqrt((1-Phi)/2));
    std::cout<<"q1: "<<q1.transpose()<<std::endl;
    c1(0) = 0;
    c1.tail(3) = angV*0.5;
    //std::cout<<"c1: "<<c1.transpose()<<std::endl;
    b1(0) = 0;
    b1.tail(3) = angA*0.5;
    b1 = 0.25*(b1-(2*omega_x(c1)*c1));
    //std::cout<<"b1: "<<b1.transpose()<<std::endl;
    a1 = q1-b1-c1-t_vec;
    std::cout<<"a1 (initial): "<<a1.transpose()<<std::endl;

    if(_pName=="l_sole")
    {
        wman_Lleg_Qcub->_ini_time = _t_int(0); wman_Lleg_Qcub->_end_time = _t_int(1);
        wman_Lleg_Qcub->a1 = a1; wman_Lleg_Qcub->b1 = b1; c1 = wman_Lleg_Qcub->c1 = c1;
        wman_Lleg_Qcub->_ini_Rot = _ini_Rot;
    }
    else if(_pName=="r_sole")
    {
        wman_Rleg_Qcub->_ini_time = _t_int(0); wman_Rleg_Qcub->_end_time = _t_int(1);
        wman_Rleg_Qcub->a1 = a1; wman_Rleg_Qcub->b1 = b1; c1 = wman_Rleg_Qcub->c1 = c1;
        wman_Rleg_Qcub->_ini_Rot = _ini_Rot;
    }
    else if(_pName=="LSoftHand")
    {
        wman_Lhand_Qcub->_ini_time = _t_int(0); wman_Lhand_Qcub->_end_time = _t_int(1);
        wman_Lhand_Qcub->a1 = a1; wman_Lhand_Qcub->b1 = b1; wman_Lhand_Qcub->c1 = c1;
        wman_Lhand_Qcub->_ini_Rot = _ini_Rot; wman_Lhand_Qcub->_des_Rot = _des_Rot;
    }
    else if(_pName=="RSoftHand")
    {
        wman_Rhand_Qcub->_ini_time = _t_int(0); wman_Rhand_Qcub->_end_time = _t_int(1);
        wman_Rhand_Qcub->a1 = a1; wman_Rhand_Qcub->b1 = b1; wman_Rhand_Qcub->c1 = c1;
        wman_Rhand_Qcub->_ini_Rot = _ini_Rot; wman_Rhand_Qcub->_des_Rot = _des_Rot;
    }
    else
    {
        std::cout<<"No trajectory found for the requested chain !!!"<<std::endl;
    }

}

void Cubic_Func::quat_spline_interpolate(const double &_dt, const std::string &_pName, Matrix3d &_dt_Rot)
{
    double tau = 0.0, t0,t1;
    Vector4d x(0.0,0.0,0.0,0.0), t_vec(1.0,0.0,0.0,0.0), a1, b1, c1;
    Matrix3d Rot_t, Ri_1;
    Rot_t = Matrix3d::Identity(3,3);
    Ri_1 = Matrix3d::Identity(3,3);
    if(_pName=="l_sole")
    {
      t0 = wman_Lleg_Qcub->_ini_time; t1 = wman_Lleg_Qcub->_end_time;
      a1 = wman_Lleg_Qcub->a1; b1 = wman_Lleg_Qcub->b1; c1 = wman_Lleg_Qcub->c1;
      Ri_1 = wman_Lleg_Qcub->_ini_Rot;
    }
    else if(_pName=="r_sole")
    {
      t0 = wman_Rleg_Qcub->_ini_time; t1 = wman_Rleg_Qcub->_end_time;
      a1 = wman_Rleg_Qcub->a1; b1 = wman_Rleg_Qcub->b1; c1 = wman_Rleg_Qcub->c1;
      Ri_1 = wman_Rleg_Qcub->_ini_Rot;
    }
    else if(_pName=="LSoftHand")
    {
        std::cout<<"Lhand values q interp: "<<std::endl;
      t0 = wman_Lhand_Qcub->_ini_time; t1 = wman_Lhand_Qcub->_end_time;
      a1 = wman_Lhand_Qcub->a1; b1 = wman_Lhand_Qcub->b1; c1 = wman_Lhand_Qcub->c1;
      Ri_1 = wman_Lhand_Qcub->_ini_Rot;
        std::cout<<"a1: "<<a1.transpose()<<std::endl;
        std::cout<<wman_Lhand_Qcub->_des_Rot<<std::endl;
    }
    else if(_pName=="RSoftHand")
    {
        std::cout<<"Rhand values q interp: "<<std::endl;
        t0 = wman_Rhand_Qcub->_ini_time; t1 = wman_Rhand_Qcub->_end_time;
        a1 = wman_Rhand_Qcub->a1; b1 = wman_Rhand_Qcub->b1; c1 = wman_Rhand_Qcub->c1;
        Ri_1 = wman_Rhand_Qcub->_ini_Rot;
        std::cout<<"a1: "<<a1.transpose()<<std::endl;
        std::cout<<wman_Rhand_Qcub->_des_Rot<<std::endl;
    }
    else
    {
        std::cout<<"No trajectory found for the requested chain !!!"<<std::endl;
    }

    tau = (_dt - t0)/(t1-t0);
    //std::cout<<"Ri_1: "<<Ri_1<<std::endl;
    //std::cout<<"Ri: "<<wman_Lhand_Qcub->_des_Rot<<std::endl;
    std::cout<<"_dt: "<<_dt<<std::endl;
    std::cout<<"tau: "<<tau<<std::endl;
    std::cout<<"a1 (interp): "<<a1.transpose()<<std::endl;
    if(tau>1)
    tau = 1.0;
    x = (a1*(std::pow(tau,3.0))) + (b1*(std::pow(tau,2.0))) + (c1*tau) + t_vec;
    std::cout<<x.transpose()*x<<std::endl;
    Rot_t = (1/(x.transpose()*x))*Ri_1*theta_x(x);
    _dt_Rot = Rot_t;
}

Matrix4d Cubic_Func::omega_x(const Vector4d &_x)
{
    double x0,x1,x2,x3;
    Matrix4d sx;
    sx.setZero();
    x0 = _x(0); x1 = _x(1); x2 = _x(2); x3 = _x(3);

    sx << x0, x1, x2, x3,
    -x1, x0, x3, -x2,
    -x2, -x3, x0, x1,
    -x3, x2, -x1, x0;

    return (sx);
}

Matrix3d Cubic_Func::theta_x(const Vector4d &_x)
{
    double x0,x1,x2,x3, x0_2,x1_2,x2_2,x3_2;

    Matrix3d Tx;
    Tx.setZero();
    x0 = _x(0); x1 = _x(1); x2 = _x(2); x3 = _x(3);
    x0_2 = std::pow(x0,2.0); x1_2 = std::pow(x1,2.0); x2_2 = std::pow(x2,2.0); x3_2 = std::pow(x3,2.0);

    Tx << (x0_2 + x1_2 - x2_2 - x3_2), 2*(x1*x2 - x3*x0), 2*(x1*x3 + x2*x0),
    2*(x1*x2 + x3*x0), (x0_2 - x1_2 + x2_2 - x3_2), 2*(x2*x3 - x1*x0),
    2*(x1*x3 - x2*x0), 2*(x2*x3 + x1*x0), (x0_2 - x1_2 - x2_2 + x3_2);

    return (Tx);
}