#include <controlled_fall_mod.h>

#define Max_Vel         0.5 // maximum joint velocity [rad/s]
#define Min_Texe        5.0 // minimum execution time for homing [sec]


#define DEG2RAD    (M_PI/180.0)

controlled_fall_mod::controlled_fall_mod(Model model0)
{
    rob_mod = model0;
    Q = VectorXd::Zero(rob_mod.dof_count);
    Qd = VectorXd::Zero(rob_mod.dof_count);
    Qdd = VectorXd::Zero(rob_mod.dof_count);
    delta_q = VectorXd::Zero(rob_mod.dof_count-6);

    robot1 = new Robot_Model(rob_mod,Q,Qd);
    wman_cub = new cub_traj[rob_mod.dof_count-6];
    wman_hcub = new cub_traj[rob_mod.dof_count-6];

}

controlled_fall_mod::~controlled_fall_mod()
{

}

void controlled_fall_mod::Init()
{
    //std::cout << "-------------------------------------Enters initialization module --------------------------"
    //          << std::endl;
    init_Param();
    init_Subs();
    init_Pubs();
    init_Srvs();
}

void controlled_fall_mod::init_Param()
{
    Q_sense = VectorXd::Zero(rob_mod.dof_count);
    Qd_sense = VectorXd::Zero(rob_mod.dof_count);
    Q_ini = VectorXd::Zero(rob_mod.dof_count-6);


    std::string temp_chain[] = {"LHipLat","LHipYaw","LHipSag","LKneeSag","LAnkSag","LAnkLat",
                                "RHipLat","RHipYaw","RHipSag","RKneeSag","RAnkSag","RAnkLat",
                                "WaistLat","WaistSag","WaistYaw","LShSag","LShLat","LShYaw",
                                "LElbj","LForearmPlate","LWrj1","LWrj2","NeckYawj","NeckPitchj",
                                "RShSag","RShLat","RShYaw","RElbj","RForearmPlate","RWrj1","RWrj2"} ;



    for(unsigned int i=0; i<31; i++)
    {
        rob_chain[i] = temp_chain[i];
    }

    readData_file("/home/rajesh/catkin_ws/src/controlled_fall/config/u_vec.txt",3,"OptInput");
    readData_file("/home/rajesh/catkin_ws/src/controlled_fall/config/x_dat.txt",3,"PendState");
    readData_file("/home/rajesh/catkin_ws/src/controlled_fall/config/time.txt",1,"time");



    poly_a = 20.0; poly_b = -30.0; poly_c = 12.0;

    Ref_pose = VectorXd::Zero(rob_mod.dof_count-6);
    Ref_pose << -0.038, -0.002, -0.30, 0.579, -0.279, 0.039,
            0.038, 0.002, -0.30, 0.579, -0.279, -0.039,
            0.0, 0.0, 0.0, 1.047, 0.174, -0.349,
            -1.919, 0.0, -0.523, 0.0, 0.0, 0.0, 1.047, -0.174, 0.349, -1.919,
            0.0, -0.523, 0.0;
    Ref_hpose = VectorXd::Zero(rob_mod.dof_count-6);
    Ref_hpose << -0.038, -0.002, -0.30, 0.579, -0.279, 0.039,
            0.038, 0.002, -0.30, 0.579, -0.279, -0.039,
            0.0, 0.0, 0.0, 0.51, 0.174, 0.09,
            -1.919, -1.57, -0.0, 1.48, 0.0, 0.0, 0.51, -0.174, 0.09, -1.919,
            1.57, -0.0, -1.57;
    Q_comp = Ref_pose;
    pRef_pose = Ref_pose;
    execute_pose = 0;
    count = 0;
    traj_count = 0;
    spline_dt = 2.0;
    resCF = 0.0;
    prev_Ind = 0;

    homing_pose = false;
    cntrlF_pose = false;
    
}

void controlled_fall_mod::init_Subs()
{
    sub1 = n.subscribe("bigman/joint_states", 1, &controlled_fall_mod::actJoints_Callback, this);
    sub2 = n.subscribe("gazebo/model_states", 1, &controlled_fall_mod::baseJoints_Callback, this);
    sub3 = n.subscribe("bigman/sensor/IMU", 1, &controlled_fall_mod::IMU_Callback, this);
}

void controlled_fall_mod::init_Pubs() {
    larm_1 = n.advertise<std_msgs::Float64>("bigman/LShSag_position_controller/command",1);
    larm_2 = n.advertise<std_msgs::Float64>("bigman/LShLat_position_controller/command",1);
    larm_3 = n.advertise<std_msgs::Float64>("bigman/LShYaw_position_controller/command",1);
    larm_4 = n.advertise<std_msgs::Float64>("bigman/LElbj_position_controller/command",1);
    larm_5 = n.advertise<std_msgs::Float64>("bigman/LForearmPlate_position_controller/command",1);
    larm_6 = n.advertise<std_msgs::Float64>("bigman/LWrj1_position_controller/command",1);
    larm_7 = n.advertise<std_msgs::Float64>("bigman/LWrj2_position_controller/command",1);

    rarm_1 = n.advertise<std_msgs::Float64>("bigman/RShSag_position_controller/command",1);
    rarm_2 = n.advertise<std_msgs::Float64>("bigman/RShLat_position_controller/command",1);
    rarm_3 = n.advertise<std_msgs::Float64>("bigman/RShYaw_position_controller/command",1);
    rarm_4 = n.advertise<std_msgs::Float64>("bigman/RElbj_position_controller/command",1);
    rarm_5 = n.advertise<std_msgs::Float64>("bigman/RForearmPlate_position_controller/command",1);
    rarm_6 = n.advertise<std_msgs::Float64>("bigman/RWrj1_position_controller/command",1);
    rarm_7 = n.advertise<std_msgs::Float64>("bigman/RWrj2_position_controller/command",1);

    lleg_1 = n.advertise<std_msgs::Float64>("bigman/LHipLat_position_controller/command",1);
    lleg_2 = n.advertise<std_msgs::Float64>("bigman/LHipYaw_position_controller/command",1);
    lleg_3 = n.advertise<std_msgs::Float64>("bigman/LHipSag_position_controller/command",1);
    lleg_4 = n.advertise<std_msgs::Float64>("bigman/LKneeSag_position_controller/command",1);
    lleg_5 = n.advertise<std_msgs::Float64>("bigman/LAnkSag_position_controller/command",1);
    lleg_6 = n.advertise<std_msgs::Float64>("bigman/LAnkLat_position_controller/command",1);

    rleg_1 = n.advertise<std_msgs::Float64>("bigman/RHipLat_position_controller/command",1);
    rleg_2 = n.advertise<std_msgs::Float64>("bigman/RHipYaw_position_controller/command",1);
    rleg_3 = n.advertise<std_msgs::Float64>("bigman/RHipSag_position_controller/command",1);
    rleg_4 = n.advertise<std_msgs::Float64>("bigman/RKneeSag_position_controller/command",1);
    rleg_5 = n.advertise<std_msgs::Float64>("bigman/RAnkSag_position_controller/command",1);
    rleg_6 = n.advertise<std_msgs::Float64>("bigman/RAnkLat_position_controller/command",1);

    torso_1 = n.advertise<std_msgs::Float64>("bigman/WaistLat_position_controller/command",1);
    torso_2 = n.advertise<std_msgs::Float64>("bigman/WaistSag_position_controller/command",1);
    torso_3 = n.advertise<std_msgs::Float64>("bigman/WaistYaw_position_controller/command",1);

    neck_1 = n.advertise<std_msgs::Float64>("bigman/NeckYawj_position_controller/command",1);
    neck_2 = n.advertise<std_msgs::Float64>("bigman/NeckPitchj_position_controller/command",1);
}

// ROS Service initialization
void controlled_fall_mod::init_Srvs()
{
    pause_Sim = n.serviceClient<std_srvs::Empty>("gazebo/pause_physics");
    Cfall_service = n.advertiseService("Activate_CtrlFall",&controlled_fall_mod::cfall_call,this);
}

// Read data from file
void controlled_fall_mod::readData_file(const char *filename, const unsigned int &dat_size, const char *VarName)
{
    std::string line;
    const char *line1;
    Vector3d dVec(0.0,0.0,0.0);
    std::vector<Vector3d> _tempV_state;
    std::ifstream myfile (filename);

    if (myfile.is_open())
    {
        while (getline(myfile, line))
        {
            line1 = line.c_str();
            std::istringstream iss(line);
            if(dat_size==3)
            {
                if(VarName=="OptInput")
                {
                    double a, b, c;
                    if (!(iss >> a >> b >> c)) { break; } // error
                    dVec << a, b, c;
                    pend_rdat.push_back(dVec);
                }
                else if(VarName=="PendState")
                {
                    double a, b, c;
                    if (!(iss >> a >> b >> c)) { break; } // error
                    dVec << a, b, c;
                    _tempV_state.push_back(dVec);
                }
            }
            else
            {
                double a;
                if (!(iss >> a)) { break; } // error
                traj_t.push_back(a);
            }

        }
        myfile.close();
    }

    if(VarName=="PendState")
    {
        pend_state = VectorXd::Zero(_tempV_state.size());
        for(unsigned int j=0; j<_tempV_state.size(); j++)
        {
            pend_state(j) = _tempV_state[j](1);
        }
    }

}

// Gets the joint values from the simulator
void controlled_fall_mod::actJoints_Callback(const sensor_msgs::JointState &msg_Ajnt)
{
    //std::cout<<"-------------------------------- Reading Joint state data ------------------------"<<std::endl;
    sen_jnt = msg_Ajnt;
}

// Gets the model xyz and RPY values from the simulator
void controlled_fall_mod::baseJoints_Callback(const gazebo_msgs::ModelStates &msg_Bjnt)
{
    //std::cout<<"-------------------------------- Reading actuated and base joint data ------------------------"<<std::endl;
    sen_baseSt = msg_Bjnt;
}

// Gets the IMU data from the simulator
void controlled_fall_mod::IMU_Callback(const sensor_msgs::Imu &msg_Imu)
{
    //std::cout<<"------------------------------------ Reading IMU data ----------------------------"<<std::endl;
    sen_IMU = msg_Imu;
}

void controlled_fall_mod::UpdateSim_timestep()
{
    t2 = ros::Time::now().toSec();
    dt = t2-t1;
    t1=t2;
}

void controlled_fall_mod::Extract_data()
{
    std::cout<<"/************************************** Extract_data **************************************/"<<std::endl;
    unsigned int Jnt_size = rob_mod.dof_count-6;

    UpdateSim_timestep();

    if((sen_jnt.position.size()>1)&&(sen_baseSt.pose.size()))
        readSim = true;

    if(sen_jnt.position.size()>1)
    {
        for(unsigned int i=0; i<Jnt_size; i++)
        {
            jnt_angs[sen_jnt.name[i]] = sen_jnt.position[i];
            jnt_vels[sen_jnt.name[i]] = sen_jnt.velocity[i];
        }
        for(unsigned int j=0; j<Jnt_size; j++)
        {
            Q_sense[j+6] = jnt_angs.find(rob_chain[j])->second;
            if(j>=29)
                std::cout<<"Last joint angle: "<<jnt_angs.find(rob_chain[j])->second<<std::endl;
            Qd_sense[j+6] = jnt_vels.find(rob_chain[j])->second;
        }
        Q_sense(30+6) = 0.0;
    }

    if(sen_baseSt.pose.size()>=1)
    {
        geometry_msgs::Pose BPdata;
        geometry_msgs::Twist BOdata;

        double rob_mass;
        robCOM.setZero(3);

        for (unsigned int k=0;k<sen_baseSt.pose.size();k++)
        {
            if (sen_baseSt.name[k]=="bigman")
            {
                BPdata = sen_baseSt.pose[k];
                BOdata = sen_baseSt.twist[k];
            }
        }

        Vector4d _Quat(0.0,0.0,0.0,0.0); Vector3d _Eul(0.0,0.0,0.0);

        _Quat[0] = BPdata.orientation.x;  _Quat[1] = BPdata.orientation.y;  _Quat[2] = BPdata.orientation.z;
        _Quat[3] = BPdata.orientation.w;

        geometry_msgs::Quaternion Qmsg;
        Qmsg.x=_Quat[0]; Qmsg.y=_Quat[1];
        Qmsg.z=_Quat[2];  Qmsg.w=_Quat[3];
        std::cout<<"Quaternion values: "<<_Quat<<std::endl;
        tf::Quaternion tfQt;
        tf::quaternionMsgToTF(Qmsg,tfQt);
        tfScalar r,p,y;
        tf::Matrix3x3(tfQt).getRPY(r,p,y,1);

        // Base position and orientation
        Q_sense[0] = BPdata.position.x;  Q_sense[1] = BPdata.position.y;  Q_sense[2] = BPdata.position.z;
        Q_sense[3] = r; Q_sense[4] = p; Q_sense[5] = y;

        // Base linear and angular velocity
        Qd_sense[0] = BOdata.linear.x; Qd_sense[1] = BOdata.linear.y; Qd_sense[2] = BOdata.linear.z;
        Qd_sense[3] = BOdata.angular.x; Qd_sense[4] = BOdata.angular.y; Qd_sense[5] = BOdata.angular.z;

        //std::cout<<"Q values: "<<Q_sense.transpose()<<std::endl;
        //std::cout<<"Qd values: "<<Qd_sense.transpose()<<std::endl;
        robot1->Get_COG(Q_sense,Qd_sense,rob_mass,robCOM);
        std::cout<<"Robot COM: "<<robCOM.transpose()<<std::endl;

        robot1->Get_COG_Velocity(Q_sense,Qd_sense,CoG_vel);

        CoG_Acc.setZero(3);
        CoG_Acc = (CoG_vel-CoG_vel_dt)/dt;
        CoG_vel_dt = CoG_vel;
    }

    geometry_msgs::Quaternion IMU_orient;
    geometry_msgs::Vector3 IMU_angVel;
    geometry_msgs::Vector3 IMU_linAcc;

    Vector4d _IMU_orient(0.0,0.0,0.0,0.0);
    Vector3d _IMU_angVel(0.0,0.0,0.0);
    Vector3d _IMU_linAcc(0.0,0.0,0.0);
    IMU_orient = sen_IMU.orientation;
    IMU_angVel = sen_IMU.angular_velocity;
    IMU_linAcc = sen_IMU.linear_acceleration;
    _IMU_orient[0] = IMU_orient.x; _IMU_orient[1] = IMU_orient.y; _IMU_orient[2] = IMU_orient.z; _IMU_orient[3] = IMU_orient.w;
    _IMU_angVel[0] = IMU_angVel.x; _IMU_angVel[1] = IMU_angVel.y; _IMU_angVel[2] = IMU_angVel.z;
    _IMU_linAcc[0] = IMU_linAcc.x; _IMU_linAcc[1] = IMU_linAcc.y; _IMU_linAcc[2] = IMU_linAcc.z;


    for(unsigned int i=0;i<IMU_sense.rows();i++)
    {
        if(i<4)
            IMU_sense[i] = _IMU_orient[i];
        else if((i>=4)&&(i<7))
            IMU_sense[i] = _IMU_angVel[i-4];
        else
            IMU_sense[i] = _IMU_linAcc[i-7];
    }
    Vector3d _Eul(0.0,0.0,0.0);

    geometry_msgs::Quaternion Qmsg;
    Qmsg.x=_IMU_orient[0];
    Qmsg.y=_IMU_orient[1];  Qmsg.z=_IMU_orient[2];  Qmsg.w=_IMU_orient[3];
    tf::Quaternion tfQt;

    tf::quaternionMsgToTF(Qmsg,tfQt);
    tfScalar r,p,y;
    tf::Matrix3x3(tfQt).getRPY(r,p,y,1);
    _Eul[0] = -r; _Eul[1] = -p; _Eul[2] = y;
    std::cout<<"/------------------------------------------ END ---------------------------------------/"<<std::endl;
}

void controlled_fall_mod::gen_cubic(const double &ini_Time, const double &end_Time, const VectorXd &iniQ,
                                    const VectorXd &endQ, const char *pName)
{
     ecl::Array<double> t_set(2);
     ecl::Array<double> y_set(2);

    for(unsigned int i=0; i<rob_mod.dof_count-6; i++)
    {
        t_set << ini_Time, end_Time;
        y_set << iniQ(i), endQ(i);
        if(pName == "CoG")
        {
            wman_cub[i]._ini_time = ini_Time;
            wman_cub[i]._end_time = end_Time;
            wman_cub[i]._iniQ = iniQ(i);
            wman_cub[i]._endQ = endQ(i);
            wman_cub[i].cubic = CubicSpline::Natural(t_set,y_set);
        }
        else if(pName == "hands")
        {
            wman_hcub[i]._ini_time = ini_Time;
            wman_hcub[i]._end_time = end_Time;
            wman_hcub[i]._iniQ = iniQ(i);
            wman_hcub[i]._endQ = endQ(i);
            wman_hcub[i].cubic = CubicSpline::Natural(t_set,y_set);
        }
        //std::cout<<"Cubic equation for joint "<<i<<":"<<wman_cub[i].cubic<<std::endl;
    }
}

void controlled_fall_mod::update_cubic()
{
    std_srvs::Empty srv;
    unsigned int asc_Ind;
    Q_ini = Q_sense.tail(rob_mod.dof_count-6);
    ini_time = ros::Time::now().toSec();
    std::cout << "Initial time: " << ini_time << std::endl;
    std::cout << "Controlled Fall Pose Selected!" << std::endl;
    MatrixXd Iden = MatrixXd::Identity(rob_mod.dof_count-6,rob_mod.dof_count-6);
    MatrixXd Zeros = MatrixXd::Zero(rob_mod.dof_count-6,6);
    MatrixXd ZeId = MatrixXd::Zero(rob_mod.dof_count-6,rob_mod.dof_count);
    ZeId.block(0,0,rob_mod.dof_count-6,6) = Zeros;
    ZeId.block(0,6,rob_mod.dof_count-6,rob_mod.dof_count-6) = Iden;
    VectorXd refVel = VectorXd::Zero(17);

    /*if(traj_count<=5)
    refVel(14) = pend_rdat[traj_count](0) + 0.0;
    else
        refVel(14) = pend_rdat[traj_count](0);*/
    std::vector<unsigned int> temp_Ind;
    temp_Ind = robot1->Extract_indices(pend_state,Q_sense[4],"geq");
    std::cout<<"temp_Ind size: "<<temp_Ind.size()<<std::endl;
    std::cout<<"temp_Ind[0]: "<<temp_Ind[0]<<std::endl;
    if(Q_sense(4)<1.25)
    {
        if(prev_Ind<=temp_Ind[0])
            prev_Ind = temp_Ind[0];
        else
            prev_Ind = prev_Ind + 1;
    }
    else
    {
        prev_Ind = 124;
        cntrlF_pose = true;
    }

    std::cout<<"prev_Ind: "<<prev_Ind<<std::endl;
    //if(temp_Ind.size()>0)
    //refVel(16) = pend_rdat[prev_Ind](0)*0.01; //pend_rdat[traj_count](0)*0.01
    if((prev_Ind>80)&&(prev_Ind<115))
    {
        //pause_Sim.call(srv);
        //std::cout<<"Simulation paused (Extension Pose) !!!"<<std::endl;
        refVel(16) = pend_rdat[prev_Ind](0)*0.075;
    }
    else
    {
        refVel(16) = pend_rdat[prev_Ind](0)*0.01;
    }
    MatrixXd pGF;
    robot1->Get_pseudo_footCOG(Q_sense,pGF);
    delta_q = ZeId*pGF*refVel;
    pRef_pose =Ref_pose;
    Ref_pose = Ref_pose + delta_q;
    gen_cubic(0,spline_dt,pRef_pose,Ref_pose,"CoG");

}

void controlled_fall_mod::get_traj(const double &_dt, const char *pName, VectorXd &_delta_q)
{
    if(pName == "CoG")
    {
        for (unsigned int j=0; j<rob_mod.dof_count-6; j++)
        {
            _delta_q(j) = wman_cub[j].cubic(_dt);
        }
    }
    else if(pName == "hands")
    {
        for (unsigned int j=0; j<rob_mod.dof_count-6; j++)
        {
            _delta_q(j) = wman_hcub[j].cubic(_dt);
        }
    }

    std::cout<<"Enters generate trajectory !"<<std::endl;
}

bool controlled_fall_mod::cfall_call(custom_srvs::InitCtrlFall::Request &req,
                                     custom_srvs::InitCtrlFall::Response &res)
{
    if(req.FallPred==1)
    {
        res.ExecCFall = 1;
        resCF = 1;
    }
    else
    {
        res.ExecCFall = 0;
    }
    return true;
}

void controlled_fall_mod::pose_sel()
{
    std::cout<<"Count: "<<count<<std::endl;
    std_srvs::Empty srv;
 if((homing_pose == false)&&(execute_pose == 0))
 {
     /*Q_ini = Q_sense.tail(rob_mod.dof_count-6);
     ini_time = ros::Time::now().toSec();
     std::cout << "Initial time: " << ini_time << std::endl;
     std::cout << "Homing Pose Selected!" << std::endl;
     Ref_pose << -0.038, -0.002, -0.30, 0.579, -0.279, 0.039,
             0.038, 0.002, -0.30, 0.579, -0.279, -0.039,
             0.0, 0.0, 0.0, 1.047, 0.174, -0.349,
             -1.919, 0.0, -0.523, 0.0, 0.0, 0.0, 1.047, -0.174, 0.349, -1.919,
             0.0, -0.523, 0.0;*/
     execute_pose = 1;
     //gen_cubic(0,spline_dt,Q_ini,Ref_pose);
     pause_Sim.call(srv);
     std::cout<<"Simulation paused (Homing Pose) !!!"<<std::endl;

 }
    else if((cntrlF_pose == false)&&(execute_pose == 1)&&(homing_pose==true))
 {
     if(traj_count<=traj_t.size())
     traj_count = traj_count + 1;
     if(traj_count==1)
     gen_cubic(0,0.5,Ref_pose,Ref_hpose,"hands");

     spline_dt = 0.01;
     execute_pose = 2;
     update_cubic();
     std::cout<<"Traj count: "<<traj_count<<" "<<pend_rdat[traj_count](0)<<std::endl;

     /*if(traj_count>=80)
     {
         std::cout<<"Simulation paused (Controlled Fall Pose) !"<<std::endl;
         pause_Sim.call(srv);
     }*/

 }
}

void controlled_fall_mod::compute_qd()
{
 std::cout<<"/******************************************* Enters compute_qd() module ************************************/"<<std::endl;

 /*VectorXd lfootPos = VectorXd::Zero(6);
 VectorXd rfootPos = VectorXd::Zero(6);
 Vector3d ref_cogVel(0.0,0.0,-0.1);
 VectorXd refVel = VectorXd::Zero(15);
 MatrixXd Iden = MatrixXd::Zero(rob_mod.dof_count-6,rob_mod.dof_count-6);
 MatrixXd Zeros = MatrixXd::Zero(6,rob_mod.dof_count-6);
 MatrixXd ZeId = MatrixXd::Zero(rob_mod.dof_count,rob_mod.dof_count);
 //ZeId.block(0,0,rob_mod.dof_count-6,6) = Zeros;
 //ZeId.block(0,rob_mod.dof_count-6,rob_mod.dof_count-6,rob_mod.dof_count-6) = Iden;
 refVel(14) = -0.1;
 MatrixXd pGF;
    if(delta_q.norm()==0)
    {
        robot1->Get_pseudo_footCOG(Q_sense,pGF);
        delta_q = pGF*refVel;
        Q_comp = Q_ini + delta_q;
    }*/

    pose_sel();
    if((pose_check()==true)&&(homing_pose==false))
    {
        homing_pose = true;
        execute_pose = 1;

    }
    else if((pose_check()==true)&&(cntrlF_pose==false))
    {
        //cntrlF_pose = true;
        //execute_pose = 2;
    }

    Q_ini = Q_sense.tail(rob_mod.dof_count-6);
    //compute_fTime(Ref_pose,Q_ini);
    current_time = ros::Time::now().toSec()-ini_time;
    std::cout<<"Current time: "<<current_time<<std::endl;
   /* if(current_time <= final_time)
    {
        for(int i=0;i<delta_q.size();i++)
            delta_q[i] = polynomial_interpolation(Ref_pose[i]-Q_ini[i],current_time,final_time);
    }
    else
    {
        for(int i=0;i<delta_q.size();i++)
            delta_q[i]= polynomial_interpolation(Ref_pose[i]-Q_ini[i],final_time,final_time);
    }
    std::cout<<"delta_q: "<<std::endl;
    std::cout<<delta_q.transpose()<<std::endl;*/
    std::cout<<"/------------------------------------------ END ---------------------------------------/"<<std::endl;
}

void controlled_fall_mod::pub_jntVal()
{
    std_msgs::Float64 msg;
    std_srvs::Empty srv;

    std::cout<<"delta_q: "<<std::endl;
    std::cout<<delta_q.transpose()<<std::endl;
    std::cout<<"Q_ini: "<<std::endl;
    std::cout<<Q_ini.transpose()<<std::endl;
    std::cout<<"Q_comp: "<<std::endl;
    std::cout<<Q_comp.transpose()<<std::endl;
    if(current_time<=spline_dt)
    {
        get_traj(current_time,"CoG",Q_comp);
        if((current_time+((traj_count-1)*spline_dt)<=0.5))
        {
            VectorXd temp_Q = VectorXd::Zero(rob_mod.dof_count-6);
            get_traj(current_time+((traj_count-1)*spline_dt),"hands",temp_Q);
            for(unsigned int j=0;j<7;j++)
            {
                Q_comp(j+15) = temp_Q(j+15);
                Q_comp(j+24) = temp_Q(j+24);
            }
        }

    }
    else
    {
        if((homing_pose==true)&&(cntrlF_pose==false))
            execute_pose = 1;
        if(traj_count>=traj_t.size())
        {
            cntrlF_pose = true;
            //pause_Sim.call(srv);
            //std::cout<<"Simulation paused (Reached Pose) !!!"<<std::endl;
        }

    }

    //Q_comp = Q_ini + delta_q;
    //Q_comp = Q_ini + delta_q;



    // Left leg joints
    msg.data = Q_comp(0);
    lleg_1.publish(msg);

    msg.data = Q_comp(1);
    lleg_2.publish(msg);

    msg.data = Q_comp(2);
    lleg_3.publish(msg);

    msg.data = Q_comp(3);
    lleg_4.publish(msg);

    msg.data = Q_comp(4);
    lleg_5.publish(msg);

    msg.data = Q_comp(5);
    lleg_6.publish(msg);

    // Right leg joints
    msg.data = Q_comp(6);
    rleg_1.publish(msg);

    msg.data = Q_comp(7);
    rleg_2.publish(msg);

    msg.data = Q_comp(8);
    rleg_3.publish(msg);

    msg.data = Q_comp(9);
    rleg_4.publish(msg);

    msg.data = Q_comp(10);
    rleg_5.publish(msg);

    msg.data = Q_comp(11);
    rleg_6.publish(msg);

    // Waist joints
    msg.data = Q_comp(12);
    torso_1.publish(msg);

    msg.data = Q_comp(13);
    torso_2.publish(msg);

    msg.data = Q_comp(14);
    torso_3.publish(msg);

    // Left arm joints
    msg.data = Q_comp(15);
    larm_1.publish(msg);

    msg.data = Q_comp(16);
    larm_2.publish(msg);

    msg.data = Q_comp(17);
    larm_3.publish(msg);

    msg.data = Q_comp(18);
    larm_4.publish(msg);

    msg.data = Q_comp(19);
    larm_5.publish(msg);

    msg.data = Q_comp(20);
    larm_6.publish(msg);

    msg.data = Q_comp(21);
    larm_7.publish(msg);


    // Neck joints
    msg.data = Q_comp(22);
    neck_1.publish(msg);

    msg.data = Q_comp(23);
    neck_2.publish(msg);

    // Right arm joints
    msg.data = Q_comp(24);
    rarm_1.publish(msg);

    msg.data = Q_comp(25);
    rarm_2.publish(msg);

    msg.data = Q_comp(26);
    rarm_3.publish(msg);

    msg.data = Q_comp(27);
    rarm_4.publish(msg);

    msg.data = Q_comp(28);
    rarm_5.publish(msg);

    msg.data = Q_comp(29);
    rarm_6.publish(msg);

    msg.data = Q_comp(30);
    rarm_7.publish(msg);
}

void controlled_fall_mod::compute_fTime(VectorXd &q_desired, VectorXd &q_initial) {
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
    std::cout<<"Initial time: "<<ini_time<<std::endl;
}

double controlled_fall_mod::polynomial_interpolation(double value_f, double time, double t_f)
{
    return (poly_a*value_f/(2.0*pow(t_f,3))*pow(time,3) + (poly_b*value_f)/(2.0*pow(t_f,4))*pow(time,4) + (poly_c*value_f)/(2.0*pow(t_f,5))*pow(time,5));
}

bool controlled_fall_mod::pose_check()
{
    bool ok=true;
    VectorXd errQ = VectorXd::Zero(Q_sense.size());

    for(int i=0;i<Q_sense.size()-6;i++)
    {
        ok = ok && (std::fabs(Q_sense[i+6]-Ref_pose[i])<0.05);
        errQ(i) = Q_sense(i)-Ref_pose(i);
    }
    //if((ok)&&(pose<=2))
    //   pose=pose+1;
    std::cout<<"Ref_Pose: "<<std::endl;
    std::cout<<Ref_pose.transpose()<<std::endl;
    std::cout<<"Current_Pose: "<<std::endl;
    std::cout<<Q_sense.transpose()<<std::endl;
    std::cout<<"Pose Check: "<<ok<<std::endl;
    std::cout<<"Error norm: "<<errQ.norm()<<std::endl;

    return ok;

}