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
    tip_mod = new TIP_Model();
    cubic_func = new Cubic_Func(rob_mod.dof_count-6,3);
    energy_step = new Energy_Stepping(model0,Q,Qd);

    esh_struct = new ESh_Struct[1];
    step_struct = new Step_Struct[1];
}

controlled_fall_mod::~controlled_fall_mod()
{

}

void controlled_fall_mod::Init()
{
    gen_func.start_block("Initialization");
    init_Param();
    init_Subs();
    init_Pubs();
    init_Srvs();
    gen_func.end_block("Initialization");
}

void controlled_fall_mod::init_Param()
{
    Q_sense = VectorXd::Zero(rob_mod.dof_count);
    Qd_sense = VectorXd::Zero(rob_mod.dof_count);

    Q_ini = VectorXd::Zero(rob_mod.dof_count-6);
    Q_cur = VectorXd::Zero(rob_mod.dof_count);


    std::string temp_chain[] = {"LHipLat","LHipYaw","LHipSag","LKneeSag","LAnkSag","LAnkLat",
                                "RHipLat","RHipYaw","RHipSag","RKneeSag","RAnkSag","RAnkLat",
                                "WaistLat","WaistSag","WaistYaw","LShSag","LShLat","LShYaw",
                                "LElbj","LForearmPlate","LWrj1","LWrj2","NeckYawj","NeckPitchj",
                                "RShSag","RShLat","RShYaw","RElbj","RForearmPlate","RWrj1","RWrj2"};

    for(unsigned int i=0; i<31; i++)
    {
        rob_chain[i] = temp_chain[i];
    }

    read_ParamFile("/home/rajesh/catkin_ws/src/controlled_fall/config/cfall_param.txt");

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

    /*Ref_hpose <<-0.05, 0.0, -0.50, 1.0, -0.45, 0.05,
            0.05, 0.0, -0.50, 1.0, -0.45, -0.05,
            0.0, 0.0, 0.0, 1.047, 0.174, -0.349,
            -1.919, 0.0, -0.523, 0.0, 0.0, 0.0, 1.047, -0.174, 0.349, -1.919,
            0.0, -0.523, 0.0;*/

    Q_comp = Ref_pose;
    Q_cur.tail(rob_mod.dof_count-6) = Ref_pose;

    rob_ht = 1.08;
    rob_mass = 142.0;
    resCF = 2;
    ini_time = 0;
    Lleg_ref.setZero(3);
    Lleg_cur.setZero(3);
    j_Llimit = VectorXd::Zero(rob_mod.dof_count);
    j_Ulimit = VectorXd::Zero(rob_mod.dof_count);
    robot1->GetLimits("/home/rajesh/catkin_ws/src/controlled_fall/config/Walkman_Jlimits.txt",j_Llimit,j_Ulimit);
    std::cout<<"No. of joints: "<<rob_mod.dof_count<<std::endl;

    esh_struct->enable = 0;
    esh_struct->cmd_vel.setZero(3);
    esh_struct->traj_count = 0;
    esh_struct->umax = 1.5;
    esh_struct->qd_ref = VectorXd::Zero(rob_mod.dof_count);

    step_struct->enable = 0;
    step_struct->traj_count = 0;
    step_struct->Kd = 0;
    step_struct->Kp = 2;
    step_struct->step_time = 0.2;
    step_struct->qd_ref = VectorXd::Zero(rob_mod.dof_count);
}

void controlled_fall_mod::init_Subs()
{
    sub1 = n.subscribe("bigman/state", 1, &controlled_fall_mod::robot_state_Callback, this);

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

void controlled_fall_mod::robot_state_Callback(const custom_msg::robot_state &msg_rob_state)
{
    robState = msg_rob_state;
    readSim = true;
}

void controlled_fall_mod::UpdateSim_timestep()
{
    t2 = ros::Time::now().toSec();
    dt = t2-t1;
    t1=t2;
    std::cout<<"time step: "<<dt<<std::endl;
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
    //std::cout<<"Lleg current pos: "<<Lleg_cur.transpose()<<std::endl;
    //std::cout<<"Lleg reference pos: "<<Lleg_ref.transpose()<<std::endl;
}
void controlled_fall_mod::Extract_data()
{
    gen_func.start_block("Extract Data");
    unsigned int Jnt_size = rob_mod.dof_count-6;

    UpdateSim_timestep();
    for(unsigned int j=0; j<rob_mod.dof_count; j++)
    {
        Q_sense(j) = robState.joint_pos[j];
        Qd_sense(j) = robState.joint_vel[j];
    }

    //double rob_mass;
     robCOM.setZero(3);
     for(unsigned int k=0; k<3; k++)
     {
         robCOM(k) = robState.cog_pos[k];
         CoG_vel(k) = robState.cog_vel[k];
         CoG_Acc(k) = robState.cog_acc[k];
     }

    res_LHforce = (sqrt(pow(robState.Lwrist_force[0],2.0)+pow(robState.Lwrist_force[1],2.0)
                        +pow(robState.Lwrist_force[2],2.0)));
    std::cout<<"Left hand force: "<<res_LHforce<<std::endl;
    res_RHforce = (sqrt(pow(robState.Rwrist_force[0],2.0)+pow(robState.Rwrist_force[0],2.0)
                        +pow(robState.Rwrist_force[0],2.0)));
    std::cout<<"Right hand force: "<<res_RHforce<<std::endl;
    std::cout<<"Q values: "<<std::endl;
    std::cout<<Q_sense.transpose()<<std::endl;
    std::cout<<"Qd values: "<<std::endl;
    std::cout<<Qd_sense.transpose()<<std::endl;
    std::cout<<"IMU orientation: "<<Q_sense.segment(3,3).transpose()<<std::endl;
    std::cout<<"IMU angular velocity: "<<Qd_sense.segment(3,3).transpose()<<std::endl;
    // Computation of Qdd

    gen_func.end_block("Extract Data");
}

void controlled_fall_mod::fall_strategy_exec(VectorXd &q_update)
{
    gen_func.start_block("Fall Strategy Execution");
    MatrixXd Na;
    VectorXd qd_ref;
    q_update = VectorXd::Zero(rob_mod.dof_count);
    // Energy Shaping
    if((resCF!=1)&&(esh_struct->fxd_body.size()==0))
    {
        eshaping_ctrl_struct();
    }
    else
    {
        if(esh_struct->enable)
        {
            eshaping_TIP_ctrlU();
            energy_step->Q_update(Q_sense,Qd_sense);
            energy_step->eshaping_control(esh_struct->fxd_body,esh_struct->cmd_vel,Na,esh_struct->qd_ref);
        }
    }

    // Stepping
    if((resCF!=1)&&(step_struct->enable))
    {
        stepping_input();
        stepping_ctrl_struct(step_struct->pos_ref);
    }
    else
    {
        if(step_struct->enable)
        energy_step->cart_stepping_control(step_struct->Kp,step_struct->Kd,dt,step_struct->qd_ref);
    }

    qd_ref = robot1->act_joint_sel()*(esh_struct->qd_ref + step_struct->qd_ref);
    update_q(qd_ref,q_update);
    Q_cur = q_update;
    gen_func.end_block("Fall Strategy Execution");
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
    step_struct->Kp = req.kp;
    step_struct->Kd = req.kd;
    std::cout<<"Gain changed successfully !!!"<<std::endl;
}

bool controlled_fall_mod::strategy_call(controlled_fall::CtrlFall_Strategies::Request &req,
                                        controlled_fall::CtrlFall_Strategies::Response &res)
{
    esh_struct->enable = req.EShaping;
    step_struct->enable = req.ImpEllip;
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


void controlled_fall_mod::compute_qd()
{
 std::cout<<"/******************************************* Enters compute_qd() module ************************************/"<<std::endl;

    Q_ini = Q_sense.tail(rob_mod.dof_count-6);
    //compute_fTime(Ref_pose,Q_ini);
    current_time = ros::Time::now().toSec()-ini_time;
    std::cout<<"Current time: "<<current_time<<std::endl;

    VectorXd q_dummy;
    fall_strategy_exec(q_dummy);

    Q_comp = q_dummy.tail(rob_mod.dof_count-6);

    std::cout<<"q_dummy: "<<std::endl;
    std::cout<<q_dummy.transpose()<<std::endl;

    std::cout<<"Q_comp: "<<std::endl;
    std::cout<<Q_comp.transpose()<<std::endl;

    std::cout<<"resCF: "<<resCF<<std::endl;
    std::cout<<"/------------------------------------------ END ---------------------------------------/"<<std::endl;
}

void controlled_fall_mod::update_q(VectorXd &_qd_ref, VectorXd &q_update)
{
    std::vector<unsigned int> indVec;
    indVec = robot1->Extract_indices(_qd_ref,2*qd_limit,"geq");
    if(indVec.size()>0)
    {
        std::cout<<"greater than the limit !!!"<<std::endl;
        for (unsigned int i=0;i<indVec.size();i++)
        {
            _qd_ref(indVec[i]) = qd_limit*gen_func.signVal(_qd_ref(indVec[i]));
        }
        indVec.clear();
    }
    VectorXd qd_update = VectorXd::Zero(rob_mod.dof_count);
    q_update = VectorXd::Zero(rob_mod.dof_count);
    std::cout<<"qd_ref: "<<std::endl;
    std::cout<<_qd_ref.transpose()<<std::endl;
    qd_update.tail(rob_mod.dof_count-6) = _qd_ref;
    q_update = Q_cur + qd_update*dt;            // for inverse kinematics control
    //q_update = qd_update;                     // for direct joint control

    robot1->jnt_lmtCheck(q_update);
}

void controlled_fall_mod::pub_jntVal()
{
    std_msgs::Float64 msg;
    std_srvs::Empty srv;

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

void controlled_fall_mod::eshaping_TIP_ctrlU()
{
    double mass_pend, ctrl_u, rd;
    unsigned int nOrt;
    mass_pend = rob_mass;
    ctrl_u = 0;
    rd = 0;

    // Time limit for control input u is not implemented yet
    Vector3d x_inst(0.0,0.0,0.0);
    Vector3d xd_inst(0.0,0.0,0.0);
    Vector3d cg_upd(0.0,0.0,0.0);

    if(std::abs(Qd_sense(4))>=2.5)
        x_inst(0) = gen_func.signVal(Qd_sense(4))*2.5;
    else
        x_inst(0) = Qd_sense(4);
    x_inst(1) = Q_sense(4); x_inst(2) = robCOM(2);

    // To be used for bypassing the fall prediction module
    /*if(((std::abs(qd_inst(4))>=0.15)&&(std::abs(q_inst(4))>=0.1)&&(resCF!=0))||
            ((std::abs(qd_inst(3))>=0.15)&&(std::abs(q_inst(3))>=0.1)&&(resCF!=0)))
        resCF = 1;*/

    // Initial Conditions
    tip_mod->control_input(x_inst,mass_pend,rd,esh_struct->umax,resCF,ros::Time::now().toSec(),ctrl_u);
    tip_mod->TIP_dynamics(ctrl_u,resCF,xd_inst,rd);
    x_inst = x_inst + xd_inst*dt;

    cg_upd(0) = robCOM(2)*cos(M_PI-x_inst(1));
    cg_upd(2) = robCOM(2)*sin(M_PI-x_inst(1));

    esh_struct->cmd_vel.setZero(3);
    esh_struct->cmd_vel(2) = ctrl_u;
}

void controlled_fall_mod::eshaping_ctrl_struct()
{
    gen_func.start_block("eshaping control structure");

    esh_struct->fxd_body.clear();
    esh_struct->torso_Ort.clear();

    esh_struct->fxd_body.push_back(rob_mod.GetBodyId("l_sole"));
    std::cout<<rob_mod.GetBodyName(esh_struct->fxd_body[0])<<std::endl;
    esh_struct->fxd_body.push_back(rob_mod.GetBodyId("r_sole"));

    for(unsigned int j=0; j<3; j++)
    {
        if(j==2)
        esh_struct->torso_Ort.push_back(j);
    }
    energy_step->eshaping_init(esh_struct->fxd_body,esh_struct->torso_Ort,K);
    gen_func.end_block("eshaping control structure");
}

void controlled_fall_mod::stepping_input()
{
    Vector3d cap_point(0.0,0.0,0.0), Lleg_pos(0.0,0.0,0.0), Rleg_pos(0.0,0.0,0.0), relPos(0.0,0.0,0.0);

    robot1->compute_capPoint(CoG_vel,rob_ht,cap_point);
    Lleg_pos = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("l_sole"),relPos,true);
    Rleg_pos = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("r_sole"),relPos,true);
    double eucl_Lleg, eucl_Rleg;

    robot1->eucl_distance(cap_point,Lleg_pos,eucl_Lleg);
    robot1->eucl_distance(cap_point,Rleg_pos,eucl_Rleg);

    step_struct->fxd_body.clear();
    step_struct->mv_body.clear();
    step_struct->pos_ref.clear();
    if(eucl_Lleg>=eucl_Rleg)
    {
        step_struct->mv_body.push_back(rob_mod.GetBodyId("l_sole"));
        step_struct->fxd_body.push_back(rob_mod.GetBodyId("r_sole"));
        step_struct->pos_ref.push_back(Lleg_pos);
    }
    else
    {
        step_struct->mv_body.push_back(rob_mod.GetBodyId("r_sole"));
        step_struct->fxd_body.push_back(rob_mod.GetBodyId("l_sole"));
        step_struct->pos_ref.push_back(Rleg_pos);
    }
}

void controlled_fall_mod::stepping_ctrl_struct(const std::vector<Vector3d> &_pos_ref)
{
    gen_func.start_block("stepping control structure");

    Vector3d cap_point(0.0,0.0,0.0), pos_diff(0.0,0.0,0.0), Leg_final_pos(0.0,0.0,0.0);
    Vector3d leg_step_check(0.16,0.08,0.0), leg_step(0.25,0.25,0.3), Leg_ini_pos(0.0,0.0,0.0);

    step_struct->fxd_body.push_back(rob_mod.GetBodyId("l_sole"));
    step_struct->mv_body.push_back(rob_mod.GetBodyId("r_sole"));

    Leg_ini_pos = step_struct->pos_ref[0];
    pos_diff = (Leg_ini_pos-cap_point);
    for(unsigned int i=0; i<3; i++)
    {
        if(std::abs(pos_diff(i))>leg_step_check(i))
            Leg_final_pos(i) = step_struct->pos_ref[0](i) + std::abs(pos_diff(i))*robot1->Sign(cap_point(i));
        else
            Leg_final_pos(i) = step_struct->pos_ref[0](i) + leg_step(i)*robot1->Sign(cap_point(i));
    }

    step_struct->pos_ref.push_back(((Leg_final_pos-Leg_ini_pos)/2)+step_struct->pos_ref[0]);
    step_struct->pos_ref.push_back(Leg_final_pos);

    if(step_struct->pos_ref.size()>1)
    {
        step_struct->step_time = 0.2;
        energy_step->cart_stepping_init(step_struct->fxd_body,step_struct->mv_body,step_struct->pos_ref,
                                        step_struct->step_time,step_struct->Kp,step_struct->Kd);
        energy_step->cart_traj_gen();
    }
    else
    {
        std::cout<<"No stepping input found !!!"<<std::endl;
    }

    gen_func.end_block("stepping control structure");
}


