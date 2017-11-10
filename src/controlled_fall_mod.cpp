#include <controlled_fall_mod.h>
#include <controlled_fall/energyState.h>
#include <controlled_fall/stateCtrl.h>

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
    wman_cart_cub = new cub_cart_traj[3];
    wman_leg_cub = new cub_cart_traj[3];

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

void controlled_fall_mod::start_block(const char *block_name)
{
    std::cout<<"/************************************************** "<<block_name<<" ***************************************/"<<std::endl;
}

void controlled_fall_mod::end_block(const char *block_name)
{
    std::cout<<"/------------------------------------------------------"<<"End of "<<block_name<<"-----------------------------------------------------/"<<std::endl;

}

// For printing vector of unsigned int to a file
void controlled_fall_mod::print_Vec(const char *filename, const VectorXd &vec)
{
    unsigned int vec_size = vec.size();
    std::ofstream outfile;
    outfile.open(filename, std::ios_base::app);
    for(unsigned int i=0;i<vec_size;i++)
    {
        outfile << vec[i]<<" ";
        if(i==vec_size-1)
        outfile <<"\n";
    }



}

void controlled_fall_mod::init_Param()
{
    Q_sense = VectorXd::Zero(rob_mod.dof_count);
    Qd_sense = VectorXd::Zero(rob_mod.dof_count);
    Qdd_sense = VectorXd::Zero(rob_mod.dof_count);
    Q_ini = VectorXd::Zero(rob_mod.dof_count-6);
    Q_cur = VectorXd::Zero(rob_mod.dof_count);
    Qd_prev = VectorXd::Zero(rob_mod.dof_count);

    std::string temp_chain[] = {"LHipLat","LHipYaw","LHipSag","LKneeSag","LAnkSag","LAnkLat",
                                "RHipLat","RHipYaw","RHipSag","RKneeSag","RAnkSag","RAnkLat",
                                "WaistLat","WaistSag","WaistYaw","LShSag","LShLat","LShYaw",
                                "LElbj","LForearmPlate","LWrj1","LWrj2","NeckYawj","NeckPitchj",
                                "RShSag","RShLat","RShYaw","RElbj","RForearmPlate","RWrj1","RWrj2"};

    for(unsigned int i=0; i<31; i++)
    {
        rob_chain[i] = temp_chain[i];
    }

    readData_file("/home/rajesh/catkin_ws/src/controlled_fall/config/u_vec.txt",3,"OptInput");
    readData_file("/home/rajesh/catkin_ws/src/controlled_fall/config/x_dat.txt",3,"PendState");
    readData_file("/home/rajesh/catkin_ws/src/controlled_fall/config/time.txt",1,"time");
    read_ParamFile("/home/rajesh/catkin_ws/src/controlled_fall/config/cfall_param.txt");

    poly_a = 20.0; poly_b = -30.0; poly_c = 12.0;
    ke = 0.0; pe = 0.0; te = 0.0;

    Ref_pose = VectorXd::Zero(rob_mod.dof_count-6);
    /*Ref_pose << -0.038, -0.002, -0.30, 0.579, -0.279, 0.039,
            0.038, 0.002, -0.30, 0.579, -0.279, -0.039,
            0.0, 0.0, 0.0, 1.047, 0.174, -0.349,
            -1.919, 0.0, -0.523, 0.0, 0.0, 0.0, 1.047, -0.174, 0.349, -1.919,
            0.0, -0.523, 0.0;*/

    Ref_pose << -0.05, 0.0, -0.50, 1.0, -0.45, 0.05,
            0.05, 0.0, -0.50, 1.0, -0.45, -0.05,
            0.0, 0.1, 0.0, 0.5, 0.25, 0.0,
            -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5, -0.25, 0.0, -1.0,
            0.0, 0.0, 0.0;

    /*Ref_pose << -0.05, 0.0, -0.50, 1.0, -0.45, 0.05,
                                0.05, 0.0, -0.50, 1.0, -0.45, -0.05,
                                0.0, 0.0, 0.0,
                                0.3, 0.15, -0.52, -2.6, 0.0, 0.0, 0.0,
                                0.0, 0.0,
                                0.3, -0.15, 0.52, -2.6, 0.0, 0.0, 0.0;*/
    Ref_hpose = VectorXd::Zero(rob_mod.dof_count-6);
    Ref_hpose << -0.038, -0.002, -0.30, 0.579, -0.279, 0.039,
            0.038, 0.002, -0.30, 0.579, -0.279, -0.039,
            0.0, 0.0, 0.0, 0.51, 0.174, 0.09,
            -1.919, -1.57, -0.0, 1.48, 0.0, 0.0, 0.51, -0.174, 0.09, -1.919,
            1.57, -0.0, -1.57;
    /*Ref_hpose << 0.0549753, 0.00839229, -0.861846, 1.47651, -0.553767, 0.0430991,
            -0.034524, 0.0123215, -0.248892, 0.674563, -0.453042, -0.100142,
            -0.000319652, 0.110873, -1.85283e-05, 0.550298, 0.274167, -0.00102958,
            -1.10466, 1.1144e-05, 0.00068598, -0.000179559, -4.57073e-05, -0.000118933,
            0.550189, -0.248175, 0.000816356, -0.999785,
            4.35653e-05, 0.000519023, 0.000169597;*/
    /*Ref_hpose <<-0.05, 0.0, -0.50, 1.0, -0.45, 0.05,
            0.05, 0.0, -0.50, 1.0, -0.45, -0.05,
            0.0, 0.0, 0.0, 1.047, 0.174, -0.349,
            -1.919, 0.0, -0.523, 0.0, 0.0, 0.0, 1.047, -0.174, 0.349, -1.919,
            0.0, -0.523, 0.0;*/
    Q_comp = Ref_pose;
    Q_cur.tail(rob_mod.dof_count-6) = Ref_pose;
    pRef_pose = Ref_pose;
    execute_pose = 0;
    count = 0;
    traj_count = 0;
    spline_dt = 2.0;
    resCF = 2;
    prev_Ind = 0;
    d_impF << 0.0,0.0;
    u_dt = 0;
    ini_time = 0;
    n_endEff = 2;
    Kp = 2.0; Kd = 0.0;
    gen_traj = 0;
    act_eshaping = 0; act_effctrl = 0; act_impellip = 0;
    len_torso = 0.657; len_upperArm = 0.338; len_lowerArm = 0.434;
    homing_pose = false;
    cntrlF_pose = false;

    j_Llimit = VectorXd::Zero(rob_mod.dof_count);
    j_Ulimit = VectorXd::Zero(rob_mod.dof_count);
    robot1->GetLimits("/home/rajesh/catkin_ws/src/controlled_fall/config/Walkman_Jlimits.txt",j_Llimit,j_Ulimit);
    std::cout<<"No. of joints: "<<rob_mod.dof_count<<std::endl;
    Vector3d tempV(0.0,0.0,0.0);
    for(unsigned int j=0;j<n_endEff;j++)
    {
        eff_MaxPos.push_back(tempV);
    }
    max_endEffPos();
}

void controlled_fall_mod::init_Subs()
{
    sub1 = n.subscribe("bigman/joint_states", 1, &controlled_fall_mod::actJoints_Callback, this);
    sub2 = n.subscribe("gazebo/model_states", 1, &controlled_fall_mod::baseJoints_Callback, this);
    sub3 = n.subscribe("bigman/sensor/IMU", 1, &controlled_fall_mod::IMU_Callback, this);
    sub4 = n.subscribe("bigman/sensor/ft_sensor/LWrist",1,&controlled_fall_mod::ft_Lwrist_Callback, this);
    sub5 = n.subscribe("bigman/sensor/ft_sensor/RWrist",1,&controlled_fall_mod::ft_Rwrist_Callback, this);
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

    cg_velZ = n.advertise<std_msgs::Float64>("bigman/cg_velZ",1);
    l_sole_accZ = n.advertise<std_msgs::Float64>("bigman/l_sole_accZ",1);

    //pub_energy = n.advertise<controlled_fall::energyState>("bigman/energy",1);
    pub_energy = n.advertise<custom_msg::energyCState>("bigman/energy",1);

    pub_ctrl_state = n.advertise<controlled_fall::stateCtrl>("bigman/controller_state",1);
}
// ROS Service initialization
void controlled_fall_mod::init_Srvs()
{
    pause_Sim = n.serviceClient<std_srvs::Empty>("gazebo/pause_physics");
    Cfall_service = n.advertiseService("Activate_CtrlFall",&controlled_fall_mod::cfall_call,this);
    Modify_Gain = n.advertiseService("Change_Gain",&controlled_fall_mod::gain_call,this);
    CtrlStrategy_Server = n.advertiseService("activate_cfall_strategy",&controlled_fall_mod::strategy_call,this);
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

void controlled_fall_mod::jnt_lmtCheck(VectorXd &_qVal)
{
    for(unsigned int i=0;i<_qVal.size()-6;i++)
    {
        if(_qVal(i+6)>j_Ulimit(i+6))
            _qVal(i+6) = j_Ulimit(i+6);
        else if(_qVal(i+6)<j_Llimit(i+6))
            _qVal(i+6) = j_Llimit(i+6);
        else
            _qVal(i+6) = _qVal(i+6);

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

void controlled_fall_mod::ft_Lwrist_Callback(const geometry_msgs::WrenchStamped &msg_ft_Lw)
{
    sen_Lwrist = msg_ft_Lw;
}

void controlled_fall_mod::ft_Rwrist_Callback(const geometry_msgs::WrenchStamped &msg_ft_Rw)
{
    sen_Rwrist = msg_ft_Rw;
}

void controlled_fall_mod::UpdateSim_timestep()
{
    t2 = ros::Time::now().toSec();
    dt = t2-t1;
    t1=t2;
    std::cout<<"time step: "<<dt<<std::endl;
}

double controlled_fall_mod::signVal(const double &val)
{
    if(val>0)
        return (1.0);
    else if(val<0)
        return (-1.0);
    else
        return(0.0);
}

void controlled_fall_mod::pub_control_state(const double &comp_time)
{
    ctrlStateData.dt = dt;
    ctrlStateData.comp_dt = comp_time;
    for(unsigned int k=0;k<Lleg_cur.size();k++)
    {
        ctrlStateData.cur_pos.push_back(Lleg_cur(k));
        ctrlStateData.ref_pos.push_back(Lleg_ref(k));
    }
    pub_ctrl_state.publish(ctrlStateData);
    ctrlStateData.cur_pos.clear();
    ctrlStateData.ref_pos.clear();
}
void controlled_fall_mod::Extract_data()
{
    std::cout<<"/************************************** Extract_data **************************************/"<<std::endl;
    unsigned int Jnt_size = rob_mod.dof_count-6;

    UpdateSim_timestep();
    Qd_prev = Qd_sense;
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
            //if(j>=24)
            //std::cout<<"Last joint angle: "<<rob_chain[j]<<" "<<jnt_angs.find(rob_chain[j])->second<<std::endl;
            Qd_sense[j+6] = jnt_vels.find(rob_chain[j])->second;
        }
    }

    if(sen_baseSt.pose.size()>=1)
    {
        geometry_msgs::Pose BPdata;
        geometry_msgs::Twist BOdata;

        //double rob_mass;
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

        tf::Matrix3x3 tfMat;		        tf::Matrix3x3(tfQt).getRPY(r,p,y,1);
        tfMat = tf::Matrix3x3(tfQt);

        //tf::Matrix3x3(tfQt).getRPY(r,p,y,1);

        // Base orientation matrix
        std::vector<tf::Vector3> tempCol;

        tempCol.push_back(tfMat.getColumn(0));
        tempCol.push_back(tfMat.getColumn(1));
        tempCol.push_back(tfMat.getColumn(2));

        for(unsigned int j=0;j<3;j++)
        {
            Base_Ort_Mat(0,j) = tempCol[j].x();
            Base_Ort_Mat(1,j) = tempCol[j].y();
            Base_Ort_Mat(2,j) = tempCol[j].z();
        }

        robot1->Quat_Eul(_Quat,_Eul);

        // Base position and orientation
        Q_sense[0] = BPdata.position.x;  Q_sense[1] = BPdata.position.y;  Q_sense[2] = BPdata.position.z;
        Q_sense[3] = _Eul[0]; Q_sense[4] = _Eul[1]; Q_sense[5] = _Eul[2];

        // Base linear and angular velocity
        Qd_sense[0] = BOdata.linear.x; Qd_sense[1] = BOdata.linear.y; Qd_sense[2] = BOdata.linear.z;
        Qd_sense[3] = BOdata.angular.x; Qd_sense[4] = BOdata.angular.y; Qd_sense[5] = BOdata.angular.z;

        std::cout<<"Q values: "<<Q_sense.transpose()<<std::endl;
        //std::cout<<"Qd values: "<<Qd_sense.transpose()<<std::endl;
        robot1->Get_COG(Q_sense,Qd_sense,rob_mass,robCOM);
        std::cout<<"Robot COM: "<<robCOM.transpose()<<std::endl;

        robot1->Get_COG_Velocity(Q_sense,Qd_sense,CoG_vel);

        robot1->Quat_Eul(_Quat,_Eul);
        CoG_Acc.setZero(3);
        CoG_Acc = (CoG_vel-CoG_vel_dt)/dt;
        CoG_vel_dt = CoG_vel;
    }

    geometry_msgs::Wrench Lforce;
    Lforce = sen_Lwrist.wrench;
    res_LHforce = (sqrt(pow(Lforce.force.x,2.0)+pow(Lforce.force.y,2.0)+pow(Lforce.force.z,2.0)));
    std::cout<<"Left hand force: "<<res_LHforce<<std::endl;

    geometry_msgs::Wrench Rforce;
    Rforce = sen_Rwrist.wrench;
    res_RHforce = (sqrt(pow(Rforce.force.x,2.0)+pow(Rforce.force.y,2.0)+pow(Rforce.force.z,2.0)));
    std::cout<<"Right hand force: "<<res_RHforce<<std::endl;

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

    /*geometry_msgs::Quaternion Qmsg;
    Qmsg.x=_IMU_orient[0];
    Qmsg.y=_IMU_orient[1];  Qmsg.z=_IMU_orient[2];  Qmsg.w=_IMU_orient[3];
    tf::Quaternion tfQt;

    tf::quaternionMsgToTF(Qmsg,tfQt);
    tfScalar r,p,y;
    tf::Matrix3x3(tfQt).getRPY(r,p,y,1);
    _Eul[0] = -r; _Eul[1] = -p; _Eul[2] = y;*/

    robot1->Quat_Eul(_IMU_orient,_Eul);
    std::cout<<"IMU orientation: "<<_Eul.transpose()<<std::endl;
    std::cout<<"IMU angular velocity: "<<_IMU_angVel.transpose()<<std::endl;
    // Computation of Qdd
    Qdd_sense = (Qd_sense-Qd_prev)/dt;

    std::cout<<"/------------------------------------------ END ---------------------------------------/"<<std::endl;
}

void controlled_fall_mod::gen_cubic_joint(const double &ini_Time, const double &end_Time, const VectorXd &iniQ,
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
            std::cout<<"check: "<<wman_cub[i].cubic(0.05)<<std::endl;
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

void controlled_fall_mod::gen_cubic_joint_via(const std::vector<double> &_t_vec, const std::vector<VectorXd> &_pos_vec,
                                              const char *pName)
{
    ecl::Array<double> t_set(_t_vec.size());
    ecl::Array<double> y_set(_t_vec.size());

    for(unsigned int i=0; i<rob_mod.dof_count-6; i++)
    {
        t_set << _t_vec[0], _t_vec[1], _t_vec[2];
        y_set << _pos_vec[0](i), _pos_vec[1](i), _pos_vec[2](i);
        if(pName == "CoG")
        {
            wman_cub[i]._ini_time = _t_vec[0];
            wman_cub[i]._end_time = _t_vec[_t_vec.size()-1];
            wman_cub[i]._iniQ = _pos_vec[0](i);
            wman_cub[i]._endQ = _pos_vec[_t_vec.size()-1](i);
            wman_cub[i].cubic = CubicSpline::Natural(t_set,y_set);
            std::cout<<"check: "<<wman_cub[i].cubic(0.05)<<std::endl;
        }
        //std::cout<<"Cubic equation for joint "<<i<<":"<<wman_cub[i].cubic<<std::endl;
    }
}

void controlled_fall_mod::gen_cubic_cart(const std::vector<double> &_t_vec, const std::vector<Vector3d> &_pos_vec, const char *pName)
{
    unsigned int nP = _t_vec.size();
    ecl::Array<double> t_set(nP);
    ecl::Array<double> y_set(nP);

    t_set << _t_vec[0], _t_vec[1], _t_vec[2];
    for(unsigned int i=0; i<3; i++)
    {
        y_set << _pos_vec[0](i),_pos_vec[1](i),_pos_vec[2](i);
        if(pName=="cog")
        {
            wman_cart_cub[i].cart_cubic = CubicSpline::Natural(t_set,y_set);
            std::cout<<wman_cart_cub[i].cart_cubic(0.1)<<std::endl;
        }
        else
        {
            wman_leg_cub[i].cart_cubic = CubicSpline::Natural(t_set,y_set);
            std::cout<<wman_leg_cub[i].cart_cubic(0.1)<<std::endl;
        }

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
    MatrixXd pGF,temp;
    std::vector<unsigned int> torso_Ort;
    torso_Ort.push_back(0);
    //torso_Ort.push_back(1);
    torso_Ort.push_back(2);
    robot1->Get_pseudo_footCOG(torso_Ort,Q_sense,temp,pGF);
    torso_Ort.clear();
    delta_q = ZeId*pGF*refVel;
    pRef_pose =Ref_pose;
    Ref_pose = Ref_pose + delta_q;
    //gen_cubic_joint(0,spline_dt,pRef_pose,Ref_pose,"CoG");
}

void controlled_fall_mod::get_traj(const double &_dt, const char *pName, VectorXd &_delta_q)
{
    if(pName == "CoG")
    {
        for (unsigned int j=0; j<rob_mod.dof_count-6; j++)
        {
            _delta_q(j) = wman_cub[j].cubic.derivative(_dt);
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

void controlled_fall_mod::sel_Ort(std::vector<unsigned int> &eff_Ort, const Vector3d &Ort_seq)
{
    for(unsigned int k=0;k<3;k++)
    {
        if(Ort_seq(k)==1)
        eff_Ort.push_back(k);
    }
}

void controlled_fall_mod::compute_capPoint(Vector3d &cap_point)
{
        double Z_ht = 1.15;
        cap_point = CoG_vel*(sqrt(Z_ht/-rob_mod.gravity(2)));
        std::cout<<"gravity: "<<-rob_mod.gravity(2)<<std::endl;
        std::cout<<"Capture point computed: "<<cap_point.transpose()<<std::endl;
}

void controlled_fall_mod::control_endEff(MatrixXd &_Jeff, MatrixXd &_pi_Jeff, VectorXd &des_endEff_vel,
                                         VectorXd &qd_endEff)
{
   /* Vector3d Lh_cur(0.0,0.0,0.0);
    Vector3d body_loc_pos(0.0,0.0,0.0);
    Vector3d Lh_ort_err, Lh_vel;
    VectorXd Lh_pose_dvel, Lh_pose_err, Lh_vel_cur, Lh_vel_des;

    VectorXd tempK,tempD;
    tempK = VectorXd::Zero(6);
    tempD = tempK;
    tempK << 2.5,2.5,2.5,2.5,2.5,2.5;
    MatrixXd Kgain;
    Kgain = tempK.asDiagonal();
    tempD = 0*(tempK/5);
    MatrixXd Dgain;
    Dgain = tempD.asDiagonal();

    Matrix3d Lh_ort_cur, Lh_ort_int;
    Lh_ort_cur.setZero();
    Lh_ort_int.setZero();
    Lh_vel_cur = VectorXd::Zero(6);

    Lh_cur = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("RSoftHand"),body_loc_pos,true);
    Lh_ort_cur = CalcBodyWorldOrientation(rob_mod,Q_sense,rob_mod.GetBodyId("RSoftHand"),true).transpose();
    Lh_vel_cur = CalcPointVelocity6D(rob_mod,Q_sense,Qd_sense,rob_mod.GetBodyId("RSoftHand"),body_loc_pos,true);

    std::cout<<"Qd_sense: "<<std::endl;
    std::cout<<Qd_sense.transpose()<<std::endl;

    tfScalar r,p,y;
    tf::Matrix3x3 tfOrt,tfOrt_des, tfOrt_int;
    tfOrt.setValue(Lh_ort_cur(0,0),Lh_ort_cur(1,0),Lh_ort_cur(2,0),
                   Lh_ort_cur(0,1),Lh_ort_cur(1,1),Lh_ort_cur(2,1),
                   Lh_ort_cur(0,2),Lh_ort_cur(1,2),Lh_ort_cur(2,2));

    tf::Matrix3x3(tfOrt).getRPY(r,p,y,1);

    Quaterniond cur_Ort_q(Lh_ort_cur);

    if(resCF!=1)
    {
        Lh_des = Lh_cur;
        Lh_des(0) = Lh_cur(0) + 0.25;
        Lh_ort_des = Lh_ort_cur;


        tfOrt_des.setIdentity();
        tfOrt_des.setRPY(-0.7854,-1.5704,0);

        tfOrt_int.setIdentity();
        tfOrt_int.setRPY(-0.7854,0.0,0.0);

        std::vector<tf::Vector3> tempCol;

        tempCol.push_back(tfOrt_int.getColumn(0));
        tempCol.push_back(tfOrt_int.getColumn(1));
        tempCol.push_back(tfOrt_int.getColumn(2));

        for(unsigned int j=0;j<3;j++)
        {
                Lh_ort_int(0,j) = tempCol[j].x();
                Lh_ort_int(1,j) = tempCol[j].y();
                Lh_ort_int(2,j) = tempCol[j].z();
        }
        //std::cout<<"Intermediate rotation: "<<std::endl;
        //std::cout<<Lh_ort_int<<std::endl;

        //Lh_ort_des = Lh_ort_int*Lh_ort_cur;
        Lh_ort_des = endEff_cData[0].ort_ref;
        tempCol.clear();
    }

    std::cout<<"desired position: "<<Lh_des.transpose()<<std::endl;
    std::cout<<"current position: "<<Lh_cur.transpose()<<std::endl;

    Vector3d eul_ang;
    eul_ang = cur_Ort_q.toRotationMatrix().eulerAngles(0,1,2);
    std::cout<<"current orientation (tf method): "<<eul_ang.transpose()<<std::endl;
    std::cout<<"rot mat: "<<std::endl;
    std::cout<<Lh_ort_cur<<std::endl;

    Quaterniond des_Ort_q(Lh_ort_des);
    eul_ang = des_Ort_q.toRotationMatrix().eulerAngles(0,1,2);
    std::cout<<"desired orientation: "<<eul_ang.transpose()<<std::endl;
    std::cout<<"rot mat: "<<std::endl;
    std::cout<<Lh_ort_des<<std::endl;


    Lh_ort_err = 0.5*((Lh_ort_cur.col(0).cross(Lh_ort_des.col(0))) + (Lh_ort_cur.col(1).cross(Lh_ort_des.col(1))) +
                      (Lh_ort_cur.col(2).cross(Lh_ort_des.col(2))));

    std::cout<<"Orientation error: "<<Lh_ort_err<<std::endl;

    MatrixXd J_lh, pJ_lh ;
    J_lh = MatrixXd::Zero(6,rob_mod.dof_count);
    pJ_lh = MatrixXd::Zero(rob_mod.dof_count,6);
    CalcPointJacobian6D(rob_mod,Q_sense,rob_mod.GetBodyId("RSoftHand"),body_loc_pos,J_lh,true);
    pJ_lh = robot1->Get_pseudoInverse(J_lh);

    Lh_pose_dvel = VectorXd::Zero(6);
    Lh_pose_dvel(0) = 0.0;
    Lh_pose_dvel(3) = 0.025;
    Lh_pose_err = VectorXd::Zero(6);
    Lh_vel_des = VectorXd::Zero(6);
    Lh_pose_err.tail(3) = Lh_des - Lh_cur;
    Lh_pose_err.head(3) = Lh_ort_err;

    std::cout<<"Kgain: "<<(Kgain*Lh_pose_err).transpose()<<std::endl;
    std::cout<<"Pgain: "<<(Dgain*(Lh_vel_des-Lh_vel_cur)).transpose()<<std::endl;
    std::cout<<"Lh_pose_dvel: "<<Lh_pose_dvel.transpose()<<std::endl;
    if(resCF==1)
    {
        qd_endEff = pJ_lh*(Lh_pose_dvel + (Kgain*Lh_pose_err) + (Dgain*(Lh_vel_des-Lh_vel_cur)));
    }

    std::cout<<"Computed qd: "<<std::endl;
    std::cout<<qd_endEff.transpose()<<std::endl;*/
    start_block("END EFFECTOR CONTROL");
    std::cout<<"Activate end-effector control: "<<act_effctrl<<std::endl;
    unsigned int nOrt = endEff_cData[0].Ort_ind_ctrl.size();
    std::cout<<endEff_cData.size()<<std::endl;
    MatrixXd J_eff, pi_J_eff, tempJ, tempJ_B;
    Matrix3d tempM3, eff_Ort_cur;
    Vector3d body_loc_pos(0.0,0.0,0.0), eff_ort_err, eff_pos_cur;
    VectorXd eff_pose_err, eff_vel_cur, eff_vel_ref, eff_vel_err, tempP, tempV;

    VectorXd tempK,tempD,tempKeff;
    tempK = VectorXd::Ones((3+nOrt)*n_endEff);
    tempD = tempK;
    tempKeff = tempK;
    tempK = tempK*(Kp*((-1.2*current_time)/(-1.2-current_time+1)));
    MatrixXd Kgain;
    Kgain = tempK.asDiagonal();
    tempD = tempD*Kd;
    MatrixXd Dgain;
    Dgain = tempD.asDiagonal();

    MatrixXd Keff_gain;
    tempKeff = tempKeff*Keff;
    Keff_gain = tempKeff.asDiagonal();

    // Initialization of the variables
    J_eff = MatrixXd::Zero((3+nOrt)*n_endEff,rob_mod.dof_count);
    _Jeff = MatrixXd::Zero((3+nOrt)*n_endEff,rob_mod.dof_count);
    pi_J_eff = MatrixXd::Zero(rob_mod.dof_count,(3+nOrt)*n_endEff);
    _pi_Jeff = MatrixXd::Zero(rob_mod.dof_count,(3+nOrt)*n_endEff);
    eff_ort_err = VectorXd::Zero(3);
    eff_vel_ref = VectorXd::Zero((3+nOrt)*n_endEff);
    eff_pose_err = VectorXd::Zero((3+nOrt)*n_endEff);
    eff_vel_err = VectorXd::Zero((3+nOrt)*n_endEff);
    eff_vel_cur = VectorXd::Zero(6);

    tempV =VectorXd::Zero(6);

    for(unsigned int j=0;j<n_endEff;j++)
    {
        std::cout<<"End Effector: "<<endEff_cData[j].lnk_name<<std::endl;
        eff_pos_cur = CalcBodyToBaseCoordinates(rob_mod,Q_sense,endEff_cData[j].body_ID,
                                                               body_loc_pos,true);
        eff_vel_cur = CalcPointVelocity6D(rob_mod,Q_sense,Qd_sense,endEff_cData[j].body_ID,
                                                         body_loc_pos,true);
        eff_Ort_cur = CalcBodyWorldOrientation(rob_mod,Q_sense,endEff_cData[j].body_ID,true).transpose();

        std::cout<<"Current Orientation: "<<std::endl;
        std::cout<<eff_Ort_cur<<std::endl;
        std::cout<<"Desired Orientation: "<<std::endl;
        std::cout<<endEff_cData[j].ort_ref<<std::endl;

        std::cout<<"Current Position: "<<std::endl;
        std::cout<<eff_pos_cur.transpose()<<std::endl;
        std::cout<<"Desired Position: "<<std::endl;
        std::cout<<endEff_cData[j].pos_ref.transpose()<<std::endl;

        eff_ort_err = 1.5*0.5*((eff_Ort_cur.col(0).cross(endEff_cData[j].ort_ref.col(0))) + (eff_Ort_cur.col(1).cross(endEff_cData[j].ort_ref.col(1))) +
                                          (eff_Ort_cur.col(2).cross(endEff_cData[j].ort_ref.col(2))));

        tempJ = MatrixXd::Zero(6,rob_mod.dof_count);
        CalcPointJacobian6D(rob_mod,Q_sense,endEff_cData[j].body_ID,body_loc_pos,tempJ,true);
        //tempJ_B = MatrixXd::Zero(6,rob_mod.dof_count);
        //CalcBodySpatialJacobian(rob_mod,Q_sense,endEff_cData[j].body_ID,tempJ_B,true);
        //tempJ.topRows(3) = tempJ_B.topRows(3);
        if(nOrt==3)
        {
          tempP = VectorXd::Zero(6);
          tempP.head(3) = eff_ort_err;
          tempP.tail(3) = endEff_cData[j].pos_ref - eff_pos_cur;

          tempV =VectorXd::Zero(6);
          tempV = eff_vel_cur;

          J_eff.block(j*(3+nOrt),0,(3+nOrt),rob_mod.dof_count) = tempJ;

        }
        else
        {
            tempP = VectorXd::Zero(3+nOrt);
            tempV = VectorXd::Zero(3+nOrt);
            for(unsigned int k=0;k<nOrt;k++)
            {
                tempP(k) = eff_ort_err(endEff_cData[j].Ort_ind_ctrl[k]);
                tempV(k) = eff_vel_cur(endEff_cData[j].Ort_ind_ctrl[k]);
                J_eff.row(k+(j*(3+nOrt))) = tempJ.row(endEff_cData[j].Ort_ind_ctrl[k]);
            }
            Vector3d tempV2(0.0,0.0,0.0);
            tempV2 = endEff_cData[j].pos_ref - eff_pos_cur;
            tempP.tail(3) = tempV2;
            tempV.tail(3) = eff_vel_cur.tail(3);
            J_eff.block(nOrt+(j*(3+nOrt)),0,3,rob_mod.dof_count) = tempJ.block(3,0,3,rob_mod.dof_count);
        }

        eff_pose_err.segment(j*(3+nOrt),3+nOrt) = tempP;
        eff_vel_err.segment(j*(3+nOrt),3+nOrt) = eff_vel_ref.segment(j*(3+nOrt),3+nOrt) - tempV;

    }
    pi_J_eff = robot1->Get_pseudoInverse(J_eff);
    //eff_pose_desVel << 0.05,0.05,0.1,0.1,0.1,0.05,0.05,0.1,0.1,0.1;
    std::cout<<"eff desired velocity: "<<des_endEff_vel.transpose()<<std::endl;
    std::cout<<"eff pose error: "<<eff_pose_err.transpose()<<std::endl;
    std::cout<<"eff vel error: "<<eff_vel_err.transpose()<<std::endl;
    std::cout<<"gain vector: "<<tempK.transpose()<<std::endl;
    std::cout<<"Keff vector: "<<tempKeff.transpose()<<std::endl;
    //std::cout<<"pseudo inverse of J:"<<std::endl;
    //std::cout<<pi_J_eff<<std::endl;
    _pi_Jeff = pi_J_eff;
    _Jeff = J_eff;

    des_endEff_vel = des_endEff_vel*((-1.2*current_time)/(-1.2-current_time+1));
    //eff_vel_err = eff_vel_err*((-1.2*current_time)/(-1.2-current_time+1));

    if((resCF==1)&&(act_effctrl==1))
    {
        qd_endEff = pi_J_eff*((Keff_gain*des_endEff_vel) + (Kgain*eff_pose_err) + (Dgain*eff_vel_err));
        std::cout<<qd_endEff.transpose()<<std::endl;
    }
    end_block(" ");
}

void controlled_fall_mod::control_legs(MatrixXd &_Jleg, MatrixXd &_pi_Jeff, VectorXd &qd_endEff)
{
  start_block("legs control");
  VectorXd Ll_pose_err, Ll_vel_cur, Ll_vel_des;
  Vector3d Ll_cur, Ll_des;
  Vector3d body_loc_pos(0.0,0.0,0.0), Ll_ort_err;
  std::vector<Vector3d> leg_pos;
  std::vector<double> time_vec;
  VectorXd tempK,tempD;
  tempK = VectorXd::Zero(6);
  tempD = tempK;
  tempK << Kp,Kp,Kp,Kp,Kp,Kp;
  MatrixXd Kgain;
  Kgain = tempK.asDiagonal();
  tempD << Kd,Kd,Kd,Kd,Kd,Kd;
  MatrixXd Dgain;
  Dgain = tempD.asDiagonal();
  double leg_traj_Dt = 0.5;

  Matrix3d Ll_ort_cur, Ll_ort_int, Ll_ort_des;
  Ll_ort_cur.setZero();
  Ll_ort_int.setZero();
  Ll_ort_des = Matrix3d::Identity(3,3);
  Ll_vel_cur = VectorXd::Zero(6);

  Ll_cur = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("l_sole"),body_loc_pos,true);
  Ll_ort_cur = CalcBodyWorldOrientation(rob_mod,Q_sense,rob_mod.GetBodyId("l_sole"),true).transpose();
  Ll_vel_cur = CalcPointVelocity6D(rob_mod,Q_sense,Qd_sense,rob_mod.GetBodyId("l_sole"),body_loc_pos,true);

  std::cout<<"Q_sense: "<<std::endl;
  std::cout<<Q_sense.transpose()<<std::endl;

  std::cout<<"Qd_sense: "<<std::endl;
  std::cout<<Qd_sense.transpose()<<std::endl;

  tfScalar r,p,y;
  tf::Matrix3x3 tfOrt,tfOrt_des, tfOrt_int;
  tfOrt.setValue(Ll_ort_cur(0,0),Ll_ort_cur(1,0),Ll_ort_cur(2,0),
                 Ll_ort_cur(0,1),Ll_ort_cur(1,1),Ll_ort_cur(2,1),
                 Ll_ort_cur(0,2),Ll_ort_cur(1,2),Ll_ort_cur(2,2));

  tf::Matrix3x3(tfOrt).getRPY(r,p,y,1);

  Quaterniond cur_Ort_q(Ll_ort_cur);


  if(resCF!=1)
  {
      leg_pos.clear();
      time_vec.clear();

      Ll_des = Ll_cur;
      Ll_des(0) = Ll_cur(0) + 0.0;
      Ll_des(1) = Ll_cur(1) + 0.0;
      Ll_des(2) = Ll_cur(2) + 0.3;

      leg_pos.push_back(Ll_cur);
      leg_pos.push_back(Ll_des);
      Ll_des(0) = Ll_cur(0) + 0.0;
      Ll_des(1) = Ll_cur(1) + 0.0;
      Ll_des(2) = Ll_cur(2) + 0.0;
      leg_pos.push_back(Ll_des);

      time_vec.push_back(0);
      time_vec.push_back(leg_traj_Dt/2);
      time_vec.push_back(leg_traj_Dt);
      gen_cubic_cart(time_vec,leg_pos,"leg");

      Ll_ort_des = Ll_ort_cur;


      tfOrt_des.setIdentity();
      tfOrt_des.setRPY(0,0,0);

      tfOrt_int.setIdentity();
      tfOrt_int.setRPY(0.0,0.0,0.0);

      std::vector<tf::Vector3> tempCol;

      tempCol.push_back(tfOrt_int.getColumn(0));
      tempCol.push_back(tfOrt_int.getColumn(1));
      tempCol.push_back(tfOrt_int.getColumn(2));

      for(unsigned int j=0;j<3;j++)
      {
              Ll_ort_int(0,j) = tempCol[j].x();
              Ll_ort_int(1,j) = tempCol[j].y();
              Ll_ort_int(2,j) = tempCol[j].z();
      }

      Ll_ort_des = Ll_ort_int;
      //Ll_ort_des = endEff_cData[0].ort_ref;
      tempCol.clear();
  }

  std::cout<<"desired position: "<<Ll_des.transpose()<<std::endl;
  std::cout<<"current position: "<<Ll_cur.transpose()<<std::endl;

  Vector3d eul_ang;
  eul_ang = cur_Ort_q.toRotationMatrix().eulerAngles(0,1,2);
  std::cout<<"current orientation (tf method): "<<eul_ang.transpose()<<std::endl;
  std::cout<<"rot mat: "<<std::endl;
  std::cout<<Ll_ort_cur<<std::endl;

  Quaterniond des_Ort_q(Ll_ort_des);
  eul_ang = des_Ort_q.toRotationMatrix().eulerAngles(0,1,2);
  std::cout<<"desired orientation: "<<eul_ang.transpose()<<std::endl;
  std::cout<<"rot mat: "<<std::endl;
  std::cout<<Ll_ort_des<<std::endl;


  Ll_ort_err = 0.5*((Ll_ort_cur.col(0).cross(Ll_ort_des.col(0))) + (Ll_ort_cur.col(1).cross(Ll_ort_des.col(1))) +
                    (Ll_ort_cur.col(2).cross(Ll_ort_des.col(2))));

  std::cout<<"Orientation error: "<<Ll_ort_err<<std::endl;

  /*if(resCF!=1)
  {
      VectorXd jnt_leg = VectorXd::Zero(qd_endEff.size());
      joint_control_leg(jnt_leg);
      gen_cubic_joint(0,leg_traj_Dt,Q_sense,jnt_leg,"CoG");
  }*/

  MatrixXd J_ll, pJ_ll ;
  J_ll = MatrixXd::Zero(6,rob_mod.dof_count);
  pJ_ll = MatrixXd::Zero(rob_mod.dof_count,6);
  CalcPointJacobian6D(rob_mod,Q_sense,rob_mod.GetBodyId("l_sole"),body_loc_pos,J_ll,true);
  pJ_ll = robot1->Get_pseudoInverse(J_ll);

    if(resCF==1)
    {
        traj_count = traj_count + 1;
        double inst_trajT = traj_count*dt;
        if(inst_trajT>leg_traj_Dt)
            inst_trajT = leg_traj_Dt;
        Ll_des(0) = wman_leg_cub[0].cart_cubic(inst_trajT);
        Ll_des(1) = wman_leg_cub[1].cart_cubic(inst_trajT);
        Ll_des(2) = wman_leg_cub[2].cart_cubic(inst_trajT);
        std::cout<<"target left leg pos: "<<Ll_des.transpose()<<std::endl;
        std::cout<<"inst_trajT: "<<inst_trajT<<std::endl;

        /*if(inst_trajT<=leg_traj_Dt)
        get_traj(inst_trajT,"CoG",qd_endEff);
        else
        qd_endEff = VectorXd::Zero(qd_endEff.size());*/
    }

  Ll_pose_err = VectorXd::Zero(6);
  Ll_vel_des = VectorXd::Zero(6);
  Ll_pose_err.tail(3) = Ll_des - Ll_cur;
  Ll_pose_err.head(3) = Ll_ort_err;


  if(resCF==1)
  {
      qd_endEff = pJ_ll*((Kgain*Ll_pose_err) + (Dgain*(Ll_vel_des-Ll_vel_cur)));
  }

  std::cout<<"leg velocity: "<<Ll_vel_cur.transpose()<<std::endl;
  std::cout<<"leg velocity (computed): "<<(J_ll*Qd_sense).transpose()<<std::endl;

  std::cout<<"Computed qd: "<<std::endl;
  std::cout<<qd_endEff.transpose()<<std::endl;
  Lleg_cur = Ll_cur;
  Lleg_ref = Ll_des;
  end_block("control legs");
}

void controlled_fall_mod::joint_control_leg(VectorXd &_qd_leg)
{
    start_block("joint control leg");

    std::vector<Math::Vector3d> _body_pos;
    std::vector<Math::Vector3d> _target_pos;
    std::vector<unsigned int> _body_id;
    _body_id.push_back(rob_mod.GetBodyId("l_sole"));
    _body_id.push_back(rob_mod.GetBodyId("r_sole"));
    Math::Vector3d _tgt_pos(0.0,0.0,0.0);
    Math::Vector3d _ini_pos(0.0,0.0,0.0);
    Vector3d relPos(0.0,0.0,0.0), Ll_des(0.0,0.0,0.0), Ll_cur(0.0,0.0,0.0);

    VectorXd q_res1 = VectorXd::Zero(rob_mod.dof_count);
    VectorXd q_res2 = VectorXd::Zero(rob_mod.dof_count);
    std::vector<VectorXd> Q_stack;
    std::vector<double> time_stack;
    double inst_trajT = 0, leg_traj_Dt = 0.1;
    bool inv_calc = false;
    unsigned int nP = 3;

    if(!gen_traj)
    {
        for (unsigned int j = 0; j < nP-1; j++)
        {
            if(j==0)
            {
                Q_stack.push_back(Q_sense);
                time_stack.push_back(0);
            }
            for (unsigned int i = 0; i < _body_id.size(); i++)
            {
                _body_pos.push_back(relPos);
                _ini_pos = CalcBodyToBaseCoordinates(rob_mod, Q_sense, _body_id[i], relPos, true);
                if ((i == 0)&&(j==0))
                {
                    _tgt_pos(0) = _ini_pos(0) + 0.15;
                    _tgt_pos(1) = _ini_pos(1) + 0.1;
                    _tgt_pos(2) = _ini_pos(2) + 0.2;
                }
                else if((i == 0)&&(j==1))
                {
                    _tgt_pos(0) = _ini_pos(0) + 0.15;
                    _tgt_pos(1) = _ini_pos(1) + 0.1;
                    _tgt_pos(2) = _ini_pos(2) + 0.2;
                }
                else
                {
                    _tgt_pos = _ini_pos;
                }
                _target_pos.push_back(_tgt_pos);
            }
            if(j==0)
                inv_calc = InverseKinematics(rob_mod, Q_sense, _body_id, _body_pos, _target_pos, q_res1, 1.0e-12, 0.01, 100);
            else
                inv_calc = InverseKinematics(rob_mod, q_res1, _body_id, _body_pos, _target_pos, q_res2, 1.0e-12, 0.01, 100);
            _body_pos.clear();
            _target_pos.clear();
            _body_id.clear();

            if(j==0)
            {
                Q_stack.push_back(q_res1);
                time_stack.push_back(leg_traj_Dt/2);
            }
            else
            {
                Q_stack.push_back(q_res2);
                time_stack.push_back(leg_traj_Dt);
            }

            gen_cubic_joint_via(time_stack, Q_stack,"CoG");
        }
        gen_traj = 1;
    }
    if(resCF == 1)
    {
        traj_count = traj_count + 1;
        inst_trajT = traj_count * dt;
        if(inst_trajT<=leg_traj_Dt)
        get_traj(inst_trajT,"CoG",_qd_leg);
        else
        _qd_leg = VectorXd::Zero(_qd_leg.size());
    }
    std::cout<<"Current position of leg: "<<(CalcBodyToBaseCoordinates(rob_mod,Q_sense,_body_id[0],relPos,true)).transpose()<<std::endl;
    std::cout<<"qd vector for leg: "<<std::endl;
    std::cout<<_qd_leg.transpose()<<std::endl;
    std::cout<<"Q_cur: "<<std::endl;
    std::cout<<Q_cur.transpose()<<std::endl;
    end_block("joint control leg");
}

void controlled_fall_mod::grad_impF(const double &impF_inst, const VectorXd &endEff_vel, const double &e,
                                    const VectorXd &normVec, VectorXd &gradVec)
{
    double epsilon = 0.025;
    MatrixXd Cmat_g, Imat_g, Jeff_g, tempJ, Zmat_g;
    VectorXd q_vec, q_vec_eps;
    Vector3d body_loc_pos(0.0,0.0,0.0);

    if(gradVec.size()!=rob_mod.dof_count);
    gradVec = VectorXd::Zero(rob_mod.dof_count);
    Imat_g = MatrixXd::Zero(rob_mod.dof_count,rob_mod.dof_count);
    Cmat_g = MatrixXd::Zero(3*n_endEff,3*n_endEff);
    Jeff_g = MatrixXd::Zero(3*n_endEff,rob_mod.dof_count);
    Zmat_g = MatrixXd::Zero(3,3);
    q_vec = VectorXd::Zero(Q_sense.size());
    q_vec = Q_sense;
    std::cout<<"Norm vector: "<<normVec.transpose()<<std::endl;
    std::cout<<"End effector velocity: "<<endEff_vel.transpose()<<std::endl;

    for(unsigned int i=6;i<q_vec.size();i++)
    {
        q_vec_eps = q_vec;
        q_vec_eps(i) = q_vec(i) + epsilon;

        Imat_g = MatrixXd::Zero(rob_mod.dof_count,rob_mod.dof_count);
        CompositeRigidBodyAlgorithm(rob_mod,q_vec_eps,Imat_g,true);
        Jeff_g = MatrixXd::Zero(3*n_endEff,rob_mod.dof_count);

        for(unsigned int k=0;k<n_endEff;k++)
        {
            tempJ = MatrixXd::Zero(3,rob_mod.dof_count);
            CalcPointJacobian(rob_mod,q_vec_eps,endEff_cData[k].body_ID,body_loc_pos,tempJ,true);
            Jeff_g.block(k*3,0,3,rob_mod.dof_count) = tempJ;
        }
        Cmat_g = MatrixXd::Zero(3*n_endEff,3*n_endEff);
        Cmat_g = Jeff_g*(Imat_g.inverse())*Jeff_g.transpose();
        //std::cout<<"Cmat_g: "<<std::endl;
        //std::cout<<Cmat_g<<std::endl;
        /*Cmat_g.block(0,3,3,3) = Zmat_g;
        Cmat_g.block(3,0,3,3) = Zmat_g;
        std::cout<<"Cmat_g(after modification): "<<std::endl;
        std::cout<<Cmat_g<<std::endl;*/
        gradVec(i) = -((1+e)*endEff_vel.dot(normVec))/(normVec.dot(Cmat_g*normVec));
        gradVec(i) = (gradVec(i) - impF_inst)/epsilon;
        //std::cout<<"gradVec: "<<i<<" "<<gradVec(i)<<std::endl;
    }
}

void controlled_fall_mod::control_impEff(VectorXd &qd_impEff)
{
    start_block("IMPACT ELLIPSOID");
    // Impact Ellipsoid
    MatrixXd Mq, inv_Mq;
    Mq = MatrixXd::Zero(rob_mod.dof_count,rob_mod.dof_count);
    inv_Mq = MatrixXd::Zero(rob_mod.dof_count,rob_mod.dof_count);
    CompositeRigidBodyAlgorithm(rob_mod,Q_sense,Mq,true);

    // Impact force calculation
    Vector3d body_loc_pos(0.0,0.0,0.0);
    VectorXd eff_vel, g_impF, normV;
    double e,impF;
    MatrixXd Cmat, Zmat;
    MatrixXd Jeff_gF,Jeff,pi_Jeff,tempC, tempJ;
    unsigned int nOrt = endEff_cData[0].Ort_ind_ctrl.size();
    e = 0.2;

    Matrix3d Roty;
    /*Roty << cos(std::abs(Q_sense(4))), 0, sin(std::abs(Q_sense(4))),
            0, 1, 0,
            -sin(std::abs(Q_sense(4))), 0, cos(std::abs(Q_sense(4)));*/
    Roty << 1,0,0,
            0,1,0,
            0,0,1;


    Jeff_gF = MatrixXd::Zero(3*n_endEff,rob_mod.dof_count);
    Jeff = MatrixXd::Zero((3+nOrt)*n_endEff,rob_mod.dof_count);
    pi_Jeff = MatrixXd::Zero(rob_mod.dof_count,(3+nOrt)*n_endEff);
    Cmat = MatrixXd::Zero(3*n_endEff,3*n_endEff);

    eff_vel = VectorXd::Zero(3*n_endEff);
    normV = VectorXd::Zero(3*n_endEff);
    g_impF = VectorXd::Zero(rob_mod.dof_count);
    inv_Mq = Mq.inverse();

    for(unsigned int i=0;i<n_endEff;i++)
    {
        std::cout<<"End Effector: "<<endEff_cData[i].lnk_name<<std::endl;
        eff_vel.segment(i*3,3) = CalcPointVelocity(rob_mod,Q_sense,Qd_sense,endEff_cData[i].body_ID,
                                                   body_loc_pos,true);
        /*if(std::abs(eff_vel(0)) >= 0.01)
            std::cout<<"check the force !!"<<std::endl;*/
        tempJ = MatrixXd::Zero(6,rob_mod.dof_count);
        CalcPointJacobian6D(rob_mod,Q_sense,endEff_cData[i].body_ID,body_loc_pos,tempJ,true);
        Jeff_gF.block(i*3,0,3,rob_mod.dof_count) = tempJ.bottomRows(3);

        /*if(nOrt==3)
        {
            Jeff.block(i*(3+nOrt),0,(3+nOrt),rob_mod.dof_count) = tempJ;
        }
        else
        {
            for(unsigned int k=0;k<nOrt;k++)
            {
                Jeff.row(k+(i*(3+nOrt))) = tempJ.row(endEff_cData[i].Ort_ind_ctrl[k]);
            }
            Jeff.block(nOrt+(i*(3+nOrt)),0,3,rob_mod.dof_count) = tempJ.block(3,0,3,rob_mod.dof_count);
        }*/
        Vector3d temp(0.0,0.0,0.0);
        temp = Roty*nVec;
        normV.segment(i*3,3) = temp;
    }

    Cmat = Jeff_gF*inv_Mq*Jeff_gF.transpose();
    //std::cout<<"Cmat: "<<std::endl;
    //std::cout<<Cmat<<std::endl;
    /*Zmat = MatrixXd::Zero(3,3);
    Cmat.block(0,3,3,3) = Zmat;
    Cmat.block(3,0,3,3) = Zmat;
    std::cout<<"Cmat(after modification): "<<std::endl;
    std::cout<<Cmat<<std::endl;*/
    impF = (-((1+e)*eff_vel.dot(normV))/(normV.dot(Cmat*normV)));
    std::cout<<"impact force: "<<impF<<std::endl;
    grad_impF(impF,eff_vel,e,normV,g_impF);

    double tempK = Kellip;
    tempK = tempK*((-1.2*current_time)/(-1.2-current_time+1));
    if((resCF==1)&&(act_impellip==1))
    qd_impEff = g_impF*tempK;

    std::cout<<"Norm vector: "<<nVec.transpose()<<std::endl;
    std::cout<<"Norm vector (rotated): "<<Roty*nVec<<std::endl;

    std::cout<<"grad_impF: "<<std::endl;
    std::cout<<g_impF.transpose()<<std::endl;

    end_block(" ");
}

bool controlled_fall_mod::cfall_call(custom_srvs::InitCtrlFall::Request &req,
                                     custom_srvs::InitCtrlFall::Response &res)
{
    if(req.FallPred==1)
    {
        res.ExecCFall = 1;
        resCF = 1;
        std::cout<<"Receives the service call !!"<<std::endl;
    }
    else
    {
        res.ExecCFall = 0;
        resCF = 0;
    }
    return true;
}

bool controlled_fall_mod::gain_call(custom_srvs::onlineGainModf::Request &req,
                                    custom_srvs::onlineGainModf::Response &res)
{
    Kp = req.kp;
    Kd = req.kd;
    std::cout<<"Gain changed successfully !!!"<<std::endl;
}

bool controlled_fall_mod::strategy_call(controlled_fall::CtrlFall_Strategies::Request &req,
                                        controlled_fall::CtrlFall_Strategies::Response &res)
{
    act_eshaping = req.EShaping;
    act_effctrl = req.EffCtrl;
    act_impellip = req.ImpEllip;
}

void controlled_fall_mod::read_ParamFile(const char *filename)
{
    std::string line;
    std::ifstream myfile (filename);
    std::vector<double> ini_vec;

    if (myfile.is_open())
    {
        while (getline(myfile, line))
        {
            std::istringstream iss(line);
            double a;
            if (!(iss >> a)) { break; } // error
            ini_vec.push_back(a);
        }
        myfile.close();
    }
    // Order of the vector [umax nVec Keff Kellip eff_des_vel qd_limit K vel_limit]
    for (unsigned int j=0;j<ini_vec.size();j++)
    {
      if(j==0)
          umax = ini_vec[j];
      else if((j>0)&&(j<=3))
          nVec(j-1) = ini_vec[j];
      else if(j==4)
          Keff = ini_vec[j];
      else if(j==5)
          Kellip = ini_vec[j];
      else if((j>5)&&(j<=8))
          eff_des_vel(j-6) = ini_vec[j];
      else if(j==9)
          qd_limit = ini_vec[j];
      else if(j==10)
          K = ini_vec[j];
      else
          vel_limit(j-11) = ini_vec[j];
    }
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
     gen_cubic_joint(0,0.5,Ref_pose,Ref_hpose,"hands");

     spline_dt = 0.01;
     execute_pose = 2;
     update_cubic();
     std::cout<<"Traj count: "<<traj_count<<" "<<pend_rdat[traj_count](0)<<std::endl;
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

    /*pose_sel();
    if((pose_check()==true)&&(homing_pose==false))
    {
        homing_pose = true;
        execute_pose = 1;

    }
    else if((pose_check()==true)&&(cntrlF_pose==false))
    {
        //cntrlF_pose = true;
        //execute_pose = 2;
    }*/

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
    VectorXd q_dummy;
    energy_shaping_CG(Q_sense,Qd_sense,robCOM,q_dummy);

    Q_comp = q_dummy.tail(rob_mod.dof_count-6);

    std::cout<<"q_dummy: "<<std::endl;
    std::cout<<q_dummy.transpose()<<std::endl;

    std::cout<<"Q_comp: "<<std::endl;
    std::cout<<Q_comp.transpose()<<std::endl;

    std::cout<<"resCF: "<<resCF<<std::endl;
    std::cout<<"/------------------------------------------ END ---------------------------------------/"<<std::endl;
}

void controlled_fall_mod::pub_jntVal()
{
    std_msgs::Float64 msg;
    std_srvs::Empty srv;

    /*std::cout<<"delta_q: "<<std::endl;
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

    }*/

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

void controlled_fall_mod::max_endEffPos()
{
    VectorXd q_loc = VectorXd::Zero(rob_mod.dof_count);
    std::string right_endEff[] = {"r_foot_upper_left_link","base_link","RShr","RSoftHand"};
    Vector3d pt1(0.0,0.0,0.0), pt2(0.0,0.0,0.0), loc_pos(0.0,0.0,0.0);
    q_loc<< 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            -0.05, 0.0, -0.50, 1.0, -0.45, 0.05,
            0.05, 0.0, -0.50, 1.0, -0.45, -0.05,
            0.0, 0.1, 0.0, 0.0, 0.0, 0.0,
            -0.15, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.15,
            0.0, 0.0, 0.0;

    // right hand max length
    pt1 = CalcBodyToBaseCoordinates(rob_mod,q_loc,rob_mod.GetBodyId("RShr"),loc_pos,true);
    pt2 = CalcBodyToBaseCoordinates(rob_mod,q_loc,rob_mod.GetBodyId("RSoftHand"),loc_pos,true);
    robot1->eucl_distance(pt1,pt2,rarm_len);
    std::cout<<"pt1: "<<pt1.transpose()<<std::endl;
    std::cout<<"pt2: "<<pt2.transpose()<<std::endl;
    std::cout<<"right arm length: "<<rarm_len<<std::endl;

    // left hand max length
    pt1 = CalcBodyToBaseCoordinates(rob_mod,q_loc,rob_mod.GetBodyId("LShr"),loc_pos,true);
    pt2 = CalcBodyToBaseCoordinates(rob_mod,q_loc,rob_mod.GetBodyId("LSoftHand"),loc_pos,true);
    robot1->eucl_distance(pt1,pt2,larm_len);
    std::cout<<"pt1: "<<pt1.transpose()<<std::endl;
    std::cout<<"pt2: "<<pt2.transpose()<<std::endl;
    std::cout<<"left arm length: "<<larm_len<<std::endl;
}

void controlled_fall_mod::energy_shaping_CG(const VectorXd &q_inst, const VectorXd &qd_inst, const Vector3d &cg_inst,
                                            VectorXd &q_update)
{
    start_block("energy shaping");
    std::cout<<"CoG instantaneous: "<<cg_inst.transpose()<<std::endl;
    std::cout<<"CoG velocity: "<<CoG_vel.transpose()<<std::endl;
    double mass_pend, ctrl_u, rd;
    unsigned int nOrt;
    mass_pend = rob_mass;
    ctrl_u = 0;
    rd = 0;

    // Time limit for control input u is not implemented yet
    Vector3d x_inst(0.0,0.0,0.0);
    Vector3d xd_inst(0.0,0.0,0.0);
    Vector3d cg_upd(0.0,0.0,0.0);
    Vector3d cg_vel (0.0,0.0,0.0);
    VectorXd ref_vel, end_Eff_refVel;

    if(std::abs(qd_inst(4))>=2.5)
        x_inst(0) = signVal(qd_inst(4))*2.5;
    else
        x_inst(0) = qd_inst(4);
    x_inst(1) = q_inst(4); x_inst(2) = cg_inst(2);

    // To be used for bypassing the fall prediction module
    /*if(((std::abs(qd_inst(4))>=0.15)&&(std::abs(q_inst(4))>=0.1)&&(resCF!=0))||
            ((std::abs(qd_inst(3))>=0.15)&&(std::abs(q_inst(3))>=0.1)&&(resCF!=0)))
        resCF = 1;*/

    std_srvs::Empty srv;
    if((res_LHforce >=1500)||(res_RHforce >=1500))
    {
        resCF = 0;
        //act_eshaping = 0;
        double temp = 0;
        //ctrl_u = 0;

        //pause_Sim.call(srv);
    }


    // Initial Conditions
    q_update = VectorXd::Zero(rob_mod.dof_count);
    q_update = q_inst;
    VectorXd qd_update = VectorXd::Zero(rob_mod.dof_count);
    control_input(x_inst,mass_pend,rd,umax,ctrl_u);
    TIP_dynamics(x_inst,ctrl_u,xd_inst,rd);
    x_inst = x_inst + xd_inst*dt;

    cg_upd(0) = cg_inst(2)*cos(M_PI-x_inst(1));
    cg_upd(2) = cg_inst(2)*sin(M_PI-x_inst(1));
    //if(act_eshaping!=1)
    ctrl_u = 0;
    cg_vel(2) = ctrl_u;
    if(resCF==1)
    {
        if(std::abs(cg_inst(1))<=0.15)
            cg_vel(1) = -0.2;
    }


    //End-Effector control
    std::cout<<"resCF: "<<resCF<<std::endl;

    Vector3d eff_curPos(0.0,0.0,0.0), waist_curPos(0.0,0.0,0.0), eff_tgtPos(0.0,0.0,0.0);
    Vector3d eff_loc_Pos(0.0,0.0,0.0), eff_vel_cmd(0.0,0.0,0.0);
    Vector3d rpy;
    Matrix3d eff_curOrt;

    Vector3d cg_tgt_pos(0.05, -0.1, 0.9);
    Vector3d error_cg(0.0,0.0,0.0);
    error_cg = cg_tgt_pos - cg_inst;
    std::vector<Vector3d> cog_traj;
    std::vector<double> time_vec;


    if(resCF==2)
    {
        cog_traj.clear();
        cog_traj.push_back(cg_inst);
        cog_traj.push_back(cg_tgt_pos);
        cog_traj.push_back(cg_inst);

        time_vec.clear();
        time_vec.push_back(0);
        time_vec.push_back(0.25);
        time_vec.push_back(0.5);

        gen_cubic_cart(time_vec,cog_traj,"cog");

    }

    MatrixXd Ja, Iden, pGF, Na, pJeff, Jeff, pJeff2, Jab, pJab, Nab;
    MatrixXd Jleg, pJleg;
    MatrixXd Zeros, Iden1, Smat;
    VectorXd qd_endEff, qd_impEllip, qd_leg, qd_ref;

    qd_leg = VectorXd::Zero(q_inst.size());
    qd_ref = VectorXd::Zero(rob_mod.dof_count-6);

    //Control the legs
    //control_legs(Jleg,pJleg,qd_leg);
      joint_control_leg(qd_leg);

    std::vector<unsigned int> torso_Ort;
    //torso_Ort.push_back(0);
    //torso_Ort.push_back(1);
    torso_Ort.push_back(2);
    robot1->Get_pseudo_footCOG(torso_Ort,q_inst,Ja,pGF);
    torso_Ort.clear();

    Iden = MatrixXd::Identity(q_inst.size(),q_inst.size());
    Na = MatrixXd::Identity(q_inst.size(),q_inst.size());
    Na = Iden - pGF*Ja;
    /*Jab = MatrixXd::Zero(Ja.rows()+Jeff.rows(),rob_mod.dof_count);
    Jab.block(0,0,Ja.rows(),rob_mod.dof_count) = Ja;
    Jab.block(Ja.rows(),0,Jeff.rows(),rob_mod.dof_count) = Jeff;
    pJab = robot1->Get_pseudoInverse(Jab);
    Nab = Iden - (pJab*Jab);*/

    qd_leg = qd_leg;

    Zeros = MatrixXd::Zero(rob_mod.dof_count-6,6);
    Iden1 = MatrixXd::Identity(rob_mod.dof_count-6,rob_mod.dof_count-6);
    Smat = MatrixXd::Zero(rob_mod.dof_count-6,rob_mod.dof_count);

    Smat.block(0,0,rob_mod.dof_count-6,6) = Zeros;
    Smat.block(0,6,rob_mod.dof_count-6,rob_mod.dof_count-6) = Iden1;

    ref_vel = VectorXd::Zero(Ja.rows());

    if(resCF==1)
    {
        /*traj_count = traj_count + 1;
        double inst_trajT = traj_count*0.002;
        if(inst_trajT>0.5)
            inst_trajT = 0.5;
        cg_tgt_pos(0) = wman_cart_cub[0].cart_cubic(inst_trajT);
        cg_tgt_pos(1) = wman_cart_cub[1].cart_cubic(inst_trajT);
        cg_tgt_pos(2) = wman_cart_cub[2].cart_cubic(inst_trajT);
        std::cout<<"target cog pos: "<<cg_tgt_pos.transpose()<<std::endl;
        ref_vel.tail(3) = 0.0*(cg_tgt_pos - robCOM);*/
    }

    std::cout<<"cog error: "<<error_cg.transpose()<<std::endl;
    std::cout<<"ref_vel: "<<ref_vel.transpose()<<std::endl;
    //qd_ref = Smat*((robot1->Get_pseudoInverse(Ja)*ref_vel)+(qd_endEff + qd_impEllip));

    qd_ref = Smat*((robot1->Get_pseudoInverse(Ja)*ref_vel)+qd_leg);

    //if(resCF==1)
    //CG_ctrl(Ja,waist_vel,qd_ref);

    std::vector<unsigned int> indVec;
    indVec = robot1->Extract_indices(qd_ref,qd_limit,"geq");
    /*if(indVec.size()>0)
    {
        std::cout<<"greater than the limit !!!"<<std::endl;
        for (unsigned int i=0;i<indVec.size();i++)
        {
            qd_ref(indVec[i]) = 2*qd_limit*signVal(qd_ref(indVec[i]));
        }
        indVec.clear();
    }*/

    std::cout<<"qd_ref: "<<std::endl;
    std::cout<<qd_ref.transpose()<<std::endl;
    qd_update.tail(rob_mod.dof_count-6) = qd_ref;
    q_update = Q_cur + qd_update*dt;            // for inverse kinematics control
    //q_update = qd_update;                         // for direct joint control

    jnt_lmtCheck(q_update);
    Q_cur = q_update;
    end_block("energy shaping");
}

void controlled_fall_mod::CG_ctrl(const MatrixXd &_Jcog_p, const Vector3d &_waist_vel, VectorXd &qd_cog_ref)
{
    start_block("CoG control check");

    MatrixXd Zeros, Iden1, Smat;
    VectorXd ref_vel;
    Vector3d error_cog(0.0,0.0,0.0), relPos(0.0,0.0,0.0);
    Vector3d tgt_cog(0.05,0.05,0.85);
    Vector3d waist_pos(0.0,0.0,0.0);

    Zeros = MatrixXd::Zero(rob_mod.dof_count-6,6);
    Iden1 = MatrixXd::Identity(rob_mod.dof_count-6,rob_mod.dof_count-6);
    Smat = MatrixXd::Zero(rob_mod.dof_count-6,rob_mod.dof_count);

    Smat.block(0,0,rob_mod.dof_count-6,6) = Zeros;
    Smat.block(0,6,rob_mod.dof_count-6,rob_mod.dof_count-6) = Iden1;

    ref_vel = VectorXd::Zero(_Jcog_p.rows());
    //waist_pos = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("Waist"),relPos,true);
    error_cog = tgt_cog - robCOM;
    ref_vel.tail(3) = Kp*error_cog + Kd*CoG_vel;

    std::cout<<"waist position: "<<waist_pos.transpose()<<std::endl;
    std::cout<<"waist error: "<<error_cog.transpose()<<std::endl;
    std::cout<<"reference velocity: "<<std::endl;
    std::cout<<ref_vel.transpose()<<std::endl;

    qd_cog_ref = Smat*((robot1->Get_pseudoInverse(_Jcog_p)*ref_vel));

    end_block("CoG control check");
}

void controlled_fall_mod::TIP_dynamics(const Vector3d &x_inst, const double &ctrl_u, Vector3d &xd_inst, double &rd)
{
    double r,g,col,col_v;
    r = x_inst(2);
    g = -rob_mod.gravity(2);
    Vector3d xdd(0,0,0);

    if((resCF!=1))
    {
        col = 1/r*(g*sin(M_PI-x_inst(1))-2*ctrl_u*x_inst(0));
        col_v = x_inst(0);
    }
    else
    {
        col = 0;
        col_v = 0;
    }
    if((resCF==1)&&(abs(x_inst(1))>1.48))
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

void controlled_fall_mod::control_input(const Vector3d &x_inst, const double &mass_pend, const double &rd,
                                        const double &umax, double &ctrl_u)
{
    double r, g, A, B, K, E_tilda;
    double acc_u;
    Vector2d comp_input(0.0,0.0);
    r = x_inst(2);
    std::cout<<"x_inst: "<<x_inst.transpose()<<std::endl;
    g = -rob_mod.gravity(2);
    A = 2*mass_pend*r*x_inst(0)*g*sin(M_PI-x_inst(1));

    B = mass_pend*r*pow(x_inst(0),2.0) + mass_pend*g*cos(M_PI-x_inst(1));
    K = 0.05;
    E_tilda = (0.5*mass_pend*pow(x_inst(2),2.0)*pow(x_inst(0),2.0) + (0.5*mass_pend*pow(rd,2.0)) - (mass_pend*g*x_inst(2)*cos(M_PI-x_inst(1))));

    if((resCF!=1))
    {
        ctrl_u = 0;
    }
    else
    {
        if(ini_time==0)
        ini_time = ros::Time::now().toSec();

        current_time = ros::Time::now().toSec() - ini_time;

        ctrl_u = ((K * B * E_tilda) + (A / B));
        if (abs(ctrl_u) > umax)
            ctrl_u = signVal(ctrl_u) * umax;
        //acc_u = (ctrl_u-u_dt)/dt;
        //if(abs(acc_u)>9)
          //  ctrl_u = u_dt + acc_u*dt;
        std::cout<<"control input velocity: "<<ctrl_u<<std::endl;
        std::cout<<"control input acceleration:"<<acc_u<<std::endl;
        std::cout<<"ini_time: "<<ini_time<<std::endl;
        std::cout<<"current_time: "<<current_time<<std::endl;
        u_dt = ctrl_u;

        comp_input(0) = ctrl_u;

        ctrl_u = ctrl_u*((-1.2*current_time)/(-1.2-current_time+1));
        std::cout<<"control input velocity: "<<ctrl_u<<std::endl;
        comp_input(1) = ctrl_u;
    }
    if((resCF==1)&&(abs(x_inst(1))>1.3))
        ctrl_u = 0;

    //print_Vec("energy_shaping_ctrlU.txt",comp_input);
}

void controlled_fall_mod::endEff_desPos(const Vector3d &waist_cur, const Vector3d &endEff_cur, const unsigned int &eff_ID,
                                        Vector3d &endEff_tgt, Vector3d &vel_cmd)
{
   //Vector3d vel_limit(1.5,0.0,0.15);
   Vector3d vel_limit(0.1,0.1,0.1);
   Vector3d des_Lhpos(0.7,0.33,1.13);
   Vector3d des_Rhpos(0.7,-0.33,1.13);

    Vector3d rel_effpos(0.0,0.0,0.0), rel_effvel(0.0,0.0,0.0);

   //Vector3d effPos_max(2*len_upperArm,0.35,1.5*(len_torso+len_lowerArm));
   //Vector3d effPos_max(1.5,0.35,0.25);
   Vector3d effPos_max(0.75,0.15,0.5);
    if(!eff_posref_set)
    {
        endEff_PosRef(endEff_cData[eff_ID].lnk_name,rel_effpos);
        eff_MaxPos[eff_ID] = rel_effpos - waist_cur;
    }

   effPos_max = eff_MaxPos[eff_ID];
   std::cout<<"waist cur: "<<waist_cur.transpose()<<std::endl;
    std::cout<<"eff max pos: "<<eff_MaxPos[eff_ID].transpose()<<std::endl;

   Matrix3d Roty;
   std::cout<<"effector position max: "<<effPos_max.transpose()<<std::endl;

   Vector3d rot_effPos_max(0.0,0.0,0.0);
   rot_effPos_max = Base_Ort_Mat*effPos_max;

   std::cout<<"effector position max (rotated): "<<rot_effPos_max.transpose()<<std::endl;

     rel_effpos = waist_cur + rot_effPos_max;
     //rel_effpos(1) = endEff_cur(1);
     endEff_tgt = rel_effpos;
    if(endEff_cData[eff_ID].lnk_name=="LSoftHand")
     endEff_tgt(1) = 0.35;
    else
     endEff_tgt(1) = -0.35;
     vel_cmd = (endEff_tgt-endEff_cur);
}

void controlled_fall_mod::endEff_OrtCtrl()
{
    double Angle = 0.0;
    Vector3d des_normV(0.0,0.0,1.0),des_normV2(0.0,1.0,0.0), cur_normV(0.0,0.0,0.0), axisV(0.0,0.0,0.0);

    unsigned int linkId;

    Vector3d curr_effPos(0.0,0.0,0.0), loc_Pos(0.0,0.0,0.0), loc_PosX, loc_PosY;
    loc_PosX = loc_Pos;
    loc_PosX(0) = loc_PosX(0) + 0.2;
    loc_PosY = loc_Pos;
    loc_PosY(1) = loc_PosY(1) + 0.2;

    for(unsigned int i=0;i<endEff_cData.size();i++)
    {
        linkId = endEff_cData[i].body_ID;
        curr_effPos = CalcBodyToBaseCoordinates(rob_mod,Q_sense,linkId,loc_Pos,true);
        Matrix3d curr_Rot;
        curr_Rot = CalcBodyWorldOrientation(rob_mod,Q_sense,linkId,true);

        cur_normV = CalcBodyToBaseCoordinates(rob_mod, Q_sense, linkId, loc_PosX, true) - curr_effPos;
        std::cout << "current norm vector: " << cur_normV / cur_normV.norm() << std::endl;
        cur_normV = cur_normV/cur_normV.norm();

        axisV = (cur_normV.cross(des_normV));
        Angle = atan2((cur_normV.cross(des_normV)).norm(), cur_normV.dot(des_normV));

        std::cout << "Axis: " << axisV.transpose() << std::endl;
        std::cout << "Angle: " << Angle << std::endl;
        tfScalar ang = Angle;
        tf::Vector3 axis;
        axis = tf::Vector3(axisV[0], axisV[1], axisV[2]);
        tf::Quaternion ortQt;
        ortQt = tf::Quaternion(axis, ang);

        tf::Matrix3x3 tfMat;
        tfMat = tf::Matrix3x3(ortQt);

        // Orientation matrix
        std::vector <tf::Vector3> tempCol;

        tempCol.push_back(tfMat.getColumn(0));
        tempCol.push_back(tfMat.getColumn(1));
        tempCol.push_back(tfMat.getColumn(2));

        Matrix3d des_RotMat = Matrix3d::Identity();
        for (unsigned int j = 0; j < 3; j++) {
            des_RotMat(0, j) = tempCol[j].x();
            des_RotMat(1, j) = tempCol[j].y();
            des_RotMat(2, j) = tempCol[j].z();
        }
        std::cout << "desired rotation matrix X:" << std::endl;
        std::cout << des_RotMat << std::endl;

        std::cout << "desired rotation mat (rotated)" << std::endl;
        std::cout << (curr_Rot.transpose())* des_RotMat << std::endl;
        endEff_cData[i].ort_ref = (curr_Rot.transpose())*des_RotMat;
        tempCol.clear();
    }
}

void controlled_fall_mod::endEff_PosRef(const std::string &link_name, Vector3d &Pos_ref)
{
    Vector3d pt_Shldr(0.0,0.0,0.0), pt_Hand(0.0,0.0,0.0), pt_Foot(0.0,0.0,0.0), loc_pos(0.0,0.0,0.0);
    double ang1, ang2, max_len;
    std::cout<<"link name: "<<link_name<<std::endl;
    // right hand max length
    if(link_name=="RSoftHand")
    {
        pt_Shldr = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("RShr"),loc_pos,true);
        pt_Hand = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("RSoftHand"),loc_pos,true);
        pt_Foot = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("RLowLeg"),loc_pos,true);
        max_len = rarm_len;
    }
    else if(link_name=="LSoftHand")
    {
        pt_Shldr = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("LShr"),loc_pos,true);
        pt_Hand = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("LSoftHand"),loc_pos,true);
        pt_Foot = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("LLowLeg"),loc_pos,true);
        max_len = larm_len;
    }

    // Maximum Energy Reduction Contact
    Vector3d Sh_vec(0.0,0.0,0.0), norm_Sh(0.0,0.0,0.0), Sh_Ft_vec(0.0,0.0,0.0), Vel_vec(0.0,0.0,0.0), normal_Sh(0.0,0.0,0.0);
    Sh_vec = pt_Hand - pt_Shldr;
    Sh_Ft_vec = pt_Foot - pt_Shldr;
    normal_Sh = Sh_vec.cross(Sh_Ft_vec);
    norm_Sh = Sh_vec/Sh_vec.norm();
    robot1->Planar_angle(Sh_vec,Sh_Ft_vec,normal_Sh,1,ang1);

    Matrix3d RotY;
    double rot_ang = 0.0;
    if(ang1>0)
    {
        rot_ang = -1*(0.7854+ang1);
        RotY << cos(rot_ang), 0, sin(rot_ang),
                0, 1, 0,
                -sin(rot_ang), 0, cos(rot_ang);
        norm_Sh = RotY*norm_Sh;
    }
    else if(ang1<0)
    {
        rot_ang = -1*(0.7854+ang1);
        RotY << cos(rot_ang), 0, sin(rot_ang),
                0, 1, 0,
                -sin(rot_ang), 0, cos(rot_ang);
        norm_Sh = RotY*norm_Sh;
    }
    else
    {
        rot_ang = -1*0.7854;
        RotY << cos(rot_ang), 0, sin(rot_ang),
                0, 1, 0,
                -sin(rot_ang), 0, cos(rot_ang);
        norm_Sh = RotY*norm_Sh;
    }

    // Rolling Motion Preventing Contact
    Vector3d normal_Vel(0.0,0.0,0.0);
    Vel_vec = CoG_vel;
    normal_Vel = Vel_vec.cross(Sh_Ft_vec);
    robot1->Planar_angle(Vel_vec,Sh_Ft_vec,normal_Vel,1,ang2);
    double alpha = 0.15;
    if((ang2<0)&&(ang2<=-0.7854))
    {
        rot_ang = alpha*(ang2+0.7854);
        RotY << cos(rot_ang), 0, sin(rot_ang),
                0, 1, 0,
                -sin(rot_ang), 0, cos(rot_ang);
        norm_Sh = RotY*norm_Sh;
    }

    Sh_vec = norm_Sh*max_len;
    pt_Hand = pt_Shldr + Sh_vec;
    Pos_ref = pt_Hand;
    std::cout<<"Pos reference: "<<Pos_ref.transpose()<<std::endl;
}
