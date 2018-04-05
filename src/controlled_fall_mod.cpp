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
    energy_step = new Energy_Stepping(model0,Q,Qd);
    energy_dist = new Energy_Dist_PolyH(model0,Q,Qd);

    esh_struct = new ESh_Struct[1];
    step_struct = new Step_Struct[1];
    edp_struct = new EDP_Struct[2];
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
    //pid_initialize();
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

    read_ParamFile("/home/user/catkin_ws/src/controlled_fall/config/cfall_param.txt");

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
    u_dt = 0;
    t1 = 0;
    Lleg_ref.setZero(3);
    Lleg_cur.setZero(3);
    edp_fb.setZero(3);
    j_Llimit = VectorXd::Zero(rob_mod.dof_count);
    j_Ulimit = VectorXd::Zero(rob_mod.dof_count);
    robot1->GetLimits("/home/user/catkin_ws/src/controlled_fall/config/Walkman_Jlimits.txt",j_Llimit,j_Ulimit);
    std::cout<<"No. of joints: "<<rob_mod.dof_count<<std::endl;

    // initial pid values
    pid_ini = MatrixXd::Zero(3,rob_mod.dof_count-6);
    gen_func.read_File2Mat("/home/user/catkin_ws/src/controlled_fall/config/pid_gains_ini.txt",pid_ini);

    // final pid values
    pid_fall = MatrixXd::Zero(3,rob_mod.dof_count-6);
    gen_func.read_File2Mat("/home/user/catkin_ws/src/controlled_fall/config/pid_gains_final.txt",pid_fall);

    jKp = 10000; jKi = 1.0; jKd = 1000;
    D_ang_th = 1.0; sh_ang_th = 1.1;  // 0.65 & 0.75 for left and right   1.0 & 1.15 for fwd  0.8 0.9
    cg_ctrl_enable = false;

    esh_struct->enable = 0;
    esh_struct->eval = 0;
    esh_struct->eval_proc = 0;
    esh_struct->cmd_vel.setZero(3);
    esh_struct->traj_count = 0;
    esh_struct->umax = umax;
    esh_struct->qd_ref = VectorXd::Zero(rob_mod.dof_count);

    step_struct->enable = 0;
    step_struct->traj_count = 0;
    step_struct->Kd = 0;
    step_struct->Kp = 2;
    step_struct->step_time = 0.2;
    step_struct->qd_ref = VectorXd::Zero(rob_mod.dof_count);
    step_struct->step_check << 0.16,0.08,0.3;
    step_struct->max_step << 0.45, 0.25, 0.3;

    edp_struct[0].enable = 0;
    edp_struct[0].qd_ref = VectorXd::Zero(rob_mod.dof_count);
    edp_struct[0].freeze_pos = 0;
    edp_struct[0].set_damp = 0;
    edp_struct[0].initialize = false;
    
    cart_hand_err = VectorXd::Zero(12);
    cur_attack_angle << 0.0,0.0;
    opt_attack_angle = cur_attack_angle;
    hand_posD = VectorXd::Zero(6);
    hand_ortD = VectorXd::Zero(6);
}

void controlled_fall_mod::init_Subs()
{
    sub1 = n.subscribe("bigman/state", 1, &controlled_fall_mod::robot_state_Callback, this);
    sub_tip = n.subscribe("bigman/tip_cfall_param", 1, &controlled_fall_mod::tip_state_Callback, this);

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
    //pub_energy = n.advertise<custom_msg::energyCState>("bigman/energy",1);

    pub_ctrl_state = n.advertise<controlled_fall::stateCtrl>("bigman/controller_state",1);
    pub_cart_err = n.advertise<custom_msg::cfallErrData>("bigman/cart_err",1);
}
// ROS Service initialization
void controlled_fall_mod::init_Srvs()
{
    pause_Sim = n.serviceClient<std_srvs::Empty>("gazebo/pause_physics");
    Cfall_service = n.advertiseService("Activate_CtrlFall",&controlled_fall_mod::cfall_call,this);
    Modify_Gain = n.advertiseService("Change_Gain",&controlled_fall_mod::gain_call,this);
    CtrlStrategy_Server = n.advertiseService("activate_cfall_strategy",&controlled_fall_mod::strategy_call,this);
    set_pid_client = n.serviceClient<custom_srvs::set_pid>("SetPID");
    set_pose_client = n.serviceClient<gazebo_msgs::SetModelState>("gazebo/set_model_state");
    call_opt_con = n.serviceClient<custom_srvs::OptConCall>("Comp_OpCon");
}

void controlled_fall_mod::robot_state_Callback(const custom_msg::robot_state &msg_rob_state)
{
    robState = msg_rob_state;
    readSim = true;
}

void controlled_fall_mod::tip_state_Callback(const custom_msg::tip_cfall& msg_opt_con)
{
    opt_con_param = msg_opt_con;
    opt_con_received = true;
}


void controlled_fall_mod::UpdateSim_timestep()
{
    t2 = ros::Time::now().toSec();
    if(((t2-t1) > 1)||((t2-t1)==0))
        dt = 0.005;
    else
    dt = t2-t1;
    t1=t2;
    std::cout<<"t1: "<<t1<<std::endl;
    std::cout<<"t2: "<<t2<<std::endl;
    std::cout<<"time step: "<<dt<<std::endl;
}

void controlled_fall_mod::pub_control_state(const double &comp_time)
{
    ctrlStateData.dt = dt;
    ctrlStateData.comp_dt = comp_time;
    for(unsigned int k=0;k<Lleg_cur.size();k++)
    {
        ctrlStateData.ref_pos.push_back(robCOM(k));
        ctrlStateData.ref_vel.push_back(CoG_vel(k));
        if(ctrlStateData.cur_pos.size()!=3)
        {
         ctrlStateData.cur_pos.push_back(0);
         ctrlStateData.cur_vel.push_back(0);
        }
    }
    pub_ctrl_state.publish(ctrlStateData);
    ctrlStateData.cur_pos.clear();
    ctrlStateData.ref_pos.clear();
    ctrlStateData.ref_vel.clear();
    ctrlStateData.cur_vel.clear();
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
	 energyData.CoG.push_back(robState.cog_pos[k]);
	 energyData.CoG.push_back(robState.cog_acc[k]);
     }

    res_LHforce = (sqrt(pow(robState.Lwrist_force[0],2.0)+pow(robState.Lwrist_force[1],2.0)
                        +pow(robState.Lwrist_force[2],2.0)));
    //std::cout<<"Left hand force: "<<res_LHforce<<std::endl;
    res_RHforce = (sqrt(pow(robState.Rwrist_force[0],2.0)+pow(robState.Rwrist_force[0],2.0)
                        +pow(robState.Rwrist_force[0],2.0)));
    //std::cout<<"Right hand force: "<<res_RHforce<<std::endl;
    /*std::cout<<"Q values: "<<std::endl;
    std::cout<<Q_sense.transpose()<<std::endl;
    std::cout<<"Qd values: "<<std::endl;
    std::cout<<Qd_sense.transpose()<<std::endl;*/
    std::cout<<"CG pos: "<<robCOM.transpose()<<std::endl;
    std::cout<<"CG acc: "<<CoG_Acc.transpose()<<std::endl;
    std::cout<<"CG vel: "<<CoG_vel.transpose()<<std::endl;
    std::cout<<"IMU orientation: "<<Q_sense.segment(3,3).transpose()<<std::endl;
    std::cout<<"IMU angular velocity: "<<Qd_sense.segment(3,3).transpose()<<std::endl;
    // Computation of Qdd

    
    // publish cartesian data    
    if((cart_hand_err(0)==0)||(cartC_err.desH_pos.size()<1))
    {
      if(cartC_err.desH_pos.size()>0)
      {
      cartC_err.desH_ort.clear();
      cartC_err.desH_pos.clear();
      cartC_err.curH_pos.clear();
      cartC_err.curH_ort.clear();
      cartC_err.cart_err.clear();
      cartC_err.cur_att_ang.clear();
      cartC_err.des_att_ang.clear();
      }
      for(unsigned int jj=0; jj<cart_hand_err.size(); jj++)
	{	     	     
	      cartC_err.cart_err.push_back(cart_hand_err(jj));
	       if(jj<3)	
	       {
		 cartC_err.desH_pos.push_back(hand_posD(jj));
		 cartC_err.desH_ort.push_back(hand_ortD(jj));
	       }
	       else if((jj>=3)&&(jj<6))
	       {
		 cartC_err.curH_pos.push_back(hand_posD(jj));
		 cartC_err.curH_ort.push_back(hand_ortD(jj));
	       }
	       
	       if(jj<2)
	       {
		 cartC_err.cur_att_ang.push_back(cur_attack_angle(jj));
		 if(opt_attack_angle(jj)>0.0)
		 {
		   if(jj==0)
		     cartC_err.des_att_ang.push_back(opt_attack_angle(jj));
		   else
		     cartC_err.des_att_ang.push_back(1.5708+(1.5708-opt_attack_angle(0))*0.75);
		 }
		 else
		 {
		   cartC_err.des_att_ang.push_back(opt_attack_angle(jj));
		 }		 
	       }
	}	   
    }
    pub_cart_err.publish(cartC_err);
    cartC_err.desH_ort.clear();
    cartC_err.desH_pos.clear();
    cartC_err.curH_pos.clear();
    cartC_err.curH_ort.clear();
    cartC_err.cart_err.clear();
    cartC_err.cur_att_ang.clear();
    cartC_err.des_att_ang.clear();
    
    gen_func.end_block("Extract Data");
}

void controlled_fall_mod::fall_strategy_exec(VectorXd &q_update)
{
    gen_func.start_block("Fall Strategy Execution");
    std::cout<<"Strategy activated: "<<std::endl;
    std::cout<<"Energy shaping: "<<esh_struct->enable<<std::endl;
    std::cout<<"Energy distribution: "<<edp_struct[0].enable<<std::endl;
    std::cout<<"Stepping : "<<step_struct->enable<<std::endl;
    MatrixXd Na, Nedp;
    VectorXd qd_ref, esh_qd_ref, step_qd_ref, edp_qd_ref;
    q_update = VectorXd::Zero(rob_mod.dof_count);
    Na = MatrixXd::Identity(rob_mod.dof_count,rob_mod.dof_count);
    Nedp = MatrixXd::Identity(rob_mod.dof_count,rob_mod.dof_count);
    esh_qd_ref = VectorXd::Zero(rob_mod.dof_count);
    step_qd_ref = esh_qd_ref;
    edp_qd_ref = esh_qd_ref;

    std_srvs::Empty srv;
    custom_srvs::OptConCall call_OptCon_srv;

    // Energy Shaping
    if((resCF==2)&&(esh_struct->fxd_body.size()==0))
    {
        eshaping_ctrl_struct();
    }
    else if(resCF==1)
    {
        if(!opt_call)
	{
	  call_OptCon_srv.request.fall_dir = 0;
	  call_OptCon_srv.request.sim_tip = 1;
	  call_opt_con.call(call_OptCon_srv);
	  opt_call = true;
	}
	
      
        if((esh_struct->enable))//&&(esh_struct->eval))
          {
                eshaping_TIP_ctrlU();
                energy_step->Q_update(Q_sense,Qd_sense);
                energy_step->eshaping_control(esh_struct->fxd_body,esh_struct->cmd_vel,Na,esh_struct->qd_ref);
                esh_qd_ref = esh_struct->qd_ref;
          }

        else
        {
            esh_struct->qd_ref = VectorXd::Zero(rob_mod.dof_count);
        }
    }

    // Stepping
    if((resCF==2)&&(step_struct->enable))
    {
        stepping_input();
        stepping_ctrl_struct();
    }
    else if(resCF==1)
    {
        energy_step->Q_update(Q_sense,Qd_sense);
        if((step_struct->enable))
        {
            std::cout<<"reference trajectory pos: "<<std::endl;
            for(unsigned int j=0; j<3; j++)
            {
                std::cout<<step_struct->pos_ref[j].transpose()<<std::endl;
            }
            bool _stop_ctrl = false;
            energy_step->cart_stepping_control(step_struct->Kp,step_struct->Kd,dt,_stop_ctrl,step_struct->qd_ref);

            MatrixXd Na;
            std::vector<unsigned int> torso_Ort_ind;
            //torso_Ort_ind.clear();
            //torso_Ort_ind.push_back(2);
            robot1->Get_NullSpace(Q_sense,step_struct->fxd_body,torso_Ort_ind,false,Na);
            step_struct->qd_ref = Na*step_struct->qd_ref;
            if(_stop_ctrl)
            {
                step_struct->enable = false;
                edp_struct->enable = true;
                esh_struct->eval = true;
                esh_struct->eval_proc = true;
                esh_struct->enable = true;
            }
            step_qd_ref = step_struct->qd_ref;
        }
    }

    // Energy distribution polyhedron
    if((resCF==1)&&(edp_struct[0].enable)&&(!edp_struct[0].initialize))
    {
      
        hand_selection();
        energy_dist->Q_update(Q_sense,Qd_sense);
        energy_dist_input();
        energy_dist->edist_init_ctrl_struct(edp_struct[0].fall_dir,robCOM,CoG_Acc);
        edp_struct[0].initialize = true;	
    }
    else if(resCF==1)
    {
        if(edp_struct[0].enable)
        {
	   // Optimal contact parameters
              if((opt_con_received)&&(!opt_con_stored))
              {		
                 opt_xpos = opt_con_param.des_xpos;		 
                 opt_attack_angle(0) = opt_con_param.attack_angles[0];
                 opt_attack_angle(1) = opt_con_param.attack_angles[1];
                 opt_energy_inj = opt_con_param.energy_inj_vel;          
                 /*edp_fb.setZero(3);  
                 edp_fb(0) = opt_energy_inj;      
                 edp_fb = gen_func.Get_rotMat(edp_struct[0].v_angle(edp_struct[0].fall_dir),"Z")*edp_fb;*/
		 opt_con_stored = true;				 
              }	  
	  
            energy_dist->Q_update(Q_sense,Qd_sense);
            energy_dist->edist_update_ctrl_struct(edp_struct[0].freeze_pos,opt_con_stored,opt_xpos,opt_attack_angle,robCOM,CoG_Acc,edp_esh_fb_angle);
            std::cout<<"edp feedback angle: "<<edp_esh_fb_angle<<std::endl;
	    Vector3d tempV(0.5,0.25,0.0);
	    if(opt_con_received)
	    {
	      //tempV.setZero(3);
	      tempV(0) = 1.0*opt_energy_inj;
	    }	    
	    //tempV.setZero(3);
	    edp_fb = gen_func.Get_rotMat(edp_esh_fb_angle,"Z")*tempV;
	    std::cout<<"edp feedback vel: "<<edp_fb.transpose()<<std::endl;
            if((std::abs(Q_sense(3))>=D_ang_th)||(std::abs(Q_sense(4))>=D_ang_th))    //0.65 for side fall and 1.0 for forward
            {
               //pause_Sim.call(srv);
               if(edp_struct[0].set_damp!=1)
               {
                   //pid_set_caller(edp_struct[0].mvbody_ID[0],1);
                   edp_struct[0].set_damp = 1;
                   std::cout<<"Damping set to the joints!!"<<std::endl;
               }
            }
            /*if((!esh_struct->enable)||(esh_struct->qd_ref(0)==0))
            {
                std::cout<<"Uses local null space proj !!!"<<std::endl;
                std::vector<unsigned int> torso_Ort_ind;
                //torso_Ort_ind.clear();
                //torso_Ort_ind.push_back(2);
                robot1->Get_NullSpace(Q_sense,edp_struct[0].fxdbody_ID,torso_Ort_ind,true,Na);
            }*/
	    
            energy_dist->control_endEff(dt,ros::Time::now().toSec(),edp_struct[0].qd_ref,Nedp,cart_hand_err,cur_attack_angle,hand_posD,hand_ortD);
	    
	// Collect cartesian data for end-eff
	cartC_err.desH_ort.clear();
        cartC_err.desH_pos.clear();
        cartC_err.curH_pos.clear();
        cartC_err.curH_ort.clear();
        cartC_err.cart_err.clear();
	cartC_err.cur_att_ang.clear();
        cartC_err.des_att_ang.clear();
	    for(unsigned int jj=0; jj<cart_hand_err.size(); jj++)
	    {	     	     
	      cartC_err.cart_err.push_back(cart_hand_err(jj));
	       if(jj<3)	
	       {
		 cartC_err.desH_pos.push_back(hand_posD(jj));
		 cartC_err.desH_ort.push_back(hand_ortD(jj));
	       }
	       else if((jj>=3)&&(jj<6))
	       {
		 cartC_err.curH_pos.push_back(hand_posD(jj));
		 cartC_err.curH_ort.push_back(hand_ortD(jj));
	       }
	       
	       if(jj<2)
	       {
		 cartC_err.cur_att_ang.push_back(cur_attack_angle(jj));
		 if(jj==0)
		   cartC_err.des_att_ang.push_back(opt_attack_angle(jj));
		 else
		   cartC_err.des_att_ang.push_back(1.5708+(1.5708-opt_attack_angle(0))*0.75);
	       }
	    }    
	    
	    if(edp_struct[0].fall_dir==2)
	      energy_dist->control_backPts(dt,ros::Time::now().toSec(),edp_struct[0].qd_ref);
            edp_qd_ref = edp_struct[0].qd_ref;
        }
    }
    
   
    // COG control
    VectorXd qd_cog;
    qd_cog = VectorXd::Zero(Q_sense.size());
    Vector3d comp_cog(0.0,0.0,0.0), comp_cog_vel(0.0,0.0,0.0);
    if(cg_ctrl_enable)
    {
        energy_step->Q_update(Q_sense,Qd_sense);
        energy_step->CG_ctrl(esh_struct->fxd_body,comp_cog,comp_cog_vel,qd_cog);
        for(unsigned int j=0; j<3; j++)
        {
            ctrlStateData.cur_pos.push_back(comp_cog(j));
            ctrlStateData.cur_vel.push_back(comp_cog_vel(j));
        }
    }

    //std::cout<<"energy shaping: qd_ref"<<std::endl;
    //std::cout<<esh_qd_ref.transpose()<<std::endl;
    //std::cout<<"stepping: qd_ref"<<std::endl;
    //std::cout<<step_qd_ref.transpose()<<std::endl;
    //std::cout<<"energy dist: qd_ref"<<std::endl;
    //std::cout<<edp_qd_ref.transpose()<<std::endl;

    qd_ref = robot1->act_joint_sel()*((Nedp*esh_qd_ref) + step_qd_ref + edp_qd_ref);
    update_q(qd_ref,q_update);
    Q_cur = q_update;

    // CoG length wrt foot
    Vector3d lfoot(0.0,0.0,0.0), rfoot(0.0,0.0,0.0), loc_pos(0.0,0.0,0.0), ref_Fpos(0.0,0.0,0.0);
    double dist = 0.0;
    lfoot = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("l_sole"),loc_pos,true);
    rfoot = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("r_sole"),loc_pos,true);
    ref_Fpos = (rfoot + lfoot)/2;
    robot1->eucl_distance(robCOM,ref_Fpos,dist);
    //std::cout<<"CoG length: "<<dist<<std::endl;
    
    // Stop active control of the robot
    if(resCF==1)
        stop_ctrl();
    
    // Publishing energy data
   /* energyData.KE = RigidBodyDynamics::Utils::CalcKineticEnergy(rob_mod,Q_sense,Qd_sense,true);
    energyData.PE = RigidBodyDynamics::Utils::CalcPotentialEnergy(rob_mod,Q_sense,true);
    energyData.TE = (energyData.PE + energyData.KE);
    pub_energy.publish(energyData);
    energyData.CoG.clear();*/
       
    gen_func.end_block("Fall Strategy Execution");
}

void controlled_fall_mod::stop_ctrl()
{
    Vector3d cut_off_pos(0.0,0.0,0.0),cut_off_pos1(0.0,0.0,0.0), hand_loc_pos(0.0,0.0,0.0);
    //if(edp_struct[0].mvbody_ID.size()>0)
    cut_off_pos1 = CalcBodyToBaseCoordinates(rob_mod,Q_sense,edp_struct[0].mvbody_ID[0],hand_loc_pos,true);
    cut_off_pos = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("LLowLeg"),hand_loc_pos,true);
    std_srvs::Empty srv;
    //std::cout<<"cut off pos: "<<cut_off_pos.transpose()<<std::endl;
    if((cut_off_pos(2)>0.001)&&(cut_off_pos1(2)<=0.15)) // 0.15
    {
        //pause_Sim.call(srv);
        esh_struct->enable = 0;
        step_struct->enable = 0;
        edp_struct[0].enable = 0;
    }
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
    edp_struct->Kp = req.kp;
    edp_struct->Kd = req.kd;
    step_struct->Kp = req.kp_step;
    step_struct->Kd = req.kd_step;
    std::cout<<"Gain changed successfully !!!"<<std::endl;
}

bool controlled_fall_mod::strategy_call(controlled_fall::CtrlFall_Strategies::Request &req,
                                        controlled_fall::CtrlFall_Strategies::Response &res)
{
    esh_struct->enable = req.EShaping;
    step_struct->enable = req.ImpEllip;
    edp_struct[0].enable = req.EffCtrl;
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

void controlled_fall_mod::hand_selection()
{
    gen_func.start_block("hand selection");
    unsigned int minInd, temp_minInd;
    unsigned int velInd;
    double Fangle = 0.0, Fangle2 = 0.0;
    Vector4d ang_comp(0.0,0.0,0.0,0.0), temp_ang_comp(0.0,0.0,0.0,0.0), sgn_ang_comp(0.0,0.0,0.0,0.0);
    Vector3d normVec(0.0,0.0,1.0);
    VectorXd tempQ;
    tempQ = VectorXd::Zero(rob_mod.dof_count);
    MatrixXd normMat = MatrixXd::Zero(4,3);
    normMat << 1.0,0.0,0.0,
               0.0,1.0,0.0,
               -1.0,0.0,0.0,
                0.0,-1.0,0.0;
            if((std::abs(CoG_vel(0))>=0.1)||(std::abs(CoG_vel(1))>=0.1)||(std::abs(CoG_vel(2))>=0.1))
            {
                for(unsigned int i=0;i<4;i++)
                {
                    robot1->Planar_angleWN(normMat.row(i),CoG_vel,2,ang_comp(i));
		    robot1->Planar_angle(normMat.row(i),CoG_vel,normVec,2,sgn_ang_comp(i));
                }
                Fangle = ang_comp.minCoeff(&minInd);
                temp_ang_comp = ang_comp;
            }
            else
            {
                Fangle = 0.0;
                minInd = 0;
            }


            std::cout<<"COG vel: "<<CoG_vel.transpose()<<std::endl;
            std::cout<<"Falling angle value: "<<Fangle<<std::endl;

                switch (minInd)
                {
                    case 0:
                    std::cout<<"Forward Fall !!!"<<std::endl;
                        edp_struct[0].n_endEff = 1;
                        edp_struct[0].plane_ref <<1.0,2.0,2.0;
                        if(Fangle<=5)
                        {
                            robot1->Get_hand_cpts("LSoftHand",edp_struct[0].mvbody_ID);
                            robot1->Get_hand_crad(tempQ,edp_struct[0].h_crad);
                            edp_struct[0].offset_pos <<0.0,-0.3,0.0;
                            edp_fb<<0.75,0.25,0;                            
                        }
                        else
                        {
                            temp_ang_comp(minInd) = 1000;
                            std::cout<<"temp_ang_comp: "<<temp_ang_comp.transpose()<<std::endl;
                            Fangle2 = temp_ang_comp.minCoeff(&temp_minInd);
                            if(CoG_vel(1)<0)
                            {
                                robot1->Get_hand_cpts("LSoftHand",edp_struct[0].mvbody_ID);
                                edp_struct[0].offset_pos <<0.0,0.3,0.0;
                                edp_fb<<0.75,-0.25,0;
                            }
                            else
                            {
                                robot1->Get_hand_cpts("LSoftHand",edp_struct[0].mvbody_ID);
                                edp_struct[0].offset_pos <<0.0,-0.3,0.0;
                                edp_fb<<0.75,0.25,0;
                            }
                            robot1->Get_hand_crad(tempQ,edp_struct[0].h_crad);
                        }
                        break;
                    case 1:
                        edp_struct[0].n_endEff = 1;
                        edp_struct[0].plane_ref <<0.0,2.0,2.0;
                        edp_struct[0].offset_pos <<0.5,0.0,0.0;
                        edp_fb<<-1.25,0.5,0;
                        robot1->Get_hand_cpts("LSoftHand",edp_struct[0].mvbody_ID);
                        robot1->Get_hand_crad(tempQ,edp_struct[0].h_crad);
                        std::cout<<"Leftside Fall !!!"<<std::endl;
                        break;
                    case 2:
                        edp_struct[0].n_endEff = 2;
                        edp_struct[0].plane_ref <<1.0,2.0,2.0;
                        edp_struct[1].plane_ref <<1.0,2.0,2.0;
                        robot1->Get_hand_cpts("LSoftHand",edp_struct[0].mvbody_ID);                        
                        robot1->Get_hand_crad(tempQ,edp_struct[0].h_crad);
			robot1->Get_hand_cpts("RSoftHand",edp_struct[1].mvbody_ID);
                        robot1->Get_hand_crad(tempQ,edp_struct[1].h_crad);
			robot1->Get_body_cpts(edp_struct[0].mvback_ID);
			edp_fb<<0.0,1.25,0.0;
                        std::cout<<"Backward Fall !!!"<<std::endl;
                        break;
                    case 3:
                        edp_struct[0].n_endEff = 1;
                        edp_struct[0].plane_ref <<0.0,2.0,2.0;
                        edp_struct[0].offset_pos <<0.3,0.0,0.0;
                        edp_fb<<-1.25,-0.5,0;
                        robot1->Get_hand_cpts("RSoftHand",edp_struct[0].mvbody_ID);
                        robot1->Get_hand_crad(tempQ,edp_struct[0].h_crad);
                        std::cout<<"Rightside Fall !!!"<<std::endl;
                        break;
                    default:
                        break;
                }

    edp_struct[0].v_angle = sgn_ang_comp;
    edp_struct[0].fall_dir = minInd;
    std::cout<<"fall angle: "<<ang_comp.transpose()<<std::endl;
    std::cout<<"fall angle (sign): "<<sgn_ang_comp.transpose()<<std::endl;
    edp_fb = gen_func.Get_rotMat(sgn_ang_comp(minInd),"Z")*edp_fb;
    gen_func.end_block("hand selection");
}

void controlled_fall_mod::energy_dist_input()
{
  gen_func.start_block("energy distribution input");
    Vector3d body_loc_pos(0.0,0.0,0.0);
    std::string ref_link[] = {"LLowLeg","RLowLeg"};
    edp_struct[0].fxdbody_ID.clear();
    std::cout<<"No. of end effectors: "<<edp_struct[0].n_endEff<<std::endl;
    for(unsigned int j=0; j<edp_struct[0].n_endEff; j++)
    {
        if(edp_struct[j].mvbody_ID[0] == rob_mod.GetBodyId("LSoftHand"))
        {
            if(edp_struct[0].fall_dir==2)
            {
                edp_struct[j].primary_ref = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("LThighUpLeg"),body_loc_pos,true);
                edp_struct[j].primary_refID = rob_mod.GetBodyId("LThighUpLeg");
            }
            else
            {
                edp_struct[j].primary_ref = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("LLowLeg"),body_loc_pos,true);
                edp_struct[j].primary_refID = rob_mod.GetBodyId("LLowLeg");	      
            }
        }
        else if(edp_struct[j].mvbody_ID[0] == rob_mod.GetBodyId("RSoftHand"))
        {
            if(edp_struct[0].fall_dir==2)
            {
                edp_struct[j].primary_ref = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("RThighUpLeg"),body_loc_pos,true);
                edp_struct[j].primary_refID = rob_mod.GetBodyId("RThighUpLeg");
            }
            else
            {
                edp_struct[j].primary_ref = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("RLowLeg"),body_loc_pos,true);
                edp_struct[j].primary_refID = rob_mod.GetBodyId("RLowLeg");
            }
        }
        else
        {
            std::cout<<"No reference chosen !!"<<std::endl;
        }

        energy_dist->energy_dist_init(edp_struct[0].n_endEff,edp_struct[j].fxdbody_ID,edp_struct[j].mvbody_ID,
                                      edp_struct[0].mvback_ID,edp_struct[j].h_crad,dt,edp_struct[j].Kp,
                                      edp_struct[j].Kd,edp_struct[j].primary_refID, edp_struct[0].plane_ref,
                                      edp_struct[j].offset_pos,edp_struct[0].v_angle,j);
    }
    edp_struct[0].fxdbody_ID.push_back(rob_mod.GetBodyId("l_sole"));
    edp_struct[0].fxdbody_ID.push_back(rob_mod.GetBodyId("r_sole"));
    gen_func.end_block("energy distribution input");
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

    //std::cout<<"q_dummy: "<<std::endl;
    //std::cout<<q_dummy.transpose()<<std::endl;

    std::cout<<"Q_comp: "<<std::endl;
    std::cout<<Q_comp.transpose()<<std::endl;

    std::cout<<"resCF: "<<resCF<<std::endl;
    std::cout<<"/------------------------------------------ END ---------------------------------------/"<<std::endl;
}

void controlled_fall_mod::update_q(VectorXd &_qd_ref, VectorXd &q_update)
{
    gen_func.start_block("update_q");
    //std::cout<<"Q_cur: "<<std::endl;
    //std::cout<<Q_cur.transpose()<<std::endl;
    std::vector<unsigned int> indVec;
    indVec = robot1->Extract_indices(_qd_ref,qd_limit,"geq");
    //std::cout<<"before limit threshold: "<<_qd_ref.transpose()<<std::endl;
    if(indVec.size()>0)
    {
        //std::cout<<"greater than the limit !!!"<<std::endl;
      std::cout<<"velocity limit exceeded !!!"<<std::endl;
        for (unsigned int i=0;i<indVec.size();i++)
        {
	  std::cout<<indVec[i]<<" ";
	  //if(indVec[i]!=14)
           // _qd_ref(indVec[i]) = qd_limit*gen_func.signVal(_qd_ref(indVec[i]));
        }
        
        indVec.clear();
    }
    std::cout<<" "<<std::endl;
    VectorXd qd_update = VectorXd::Zero(rob_mod.dof_count);
    q_update = VectorXd::Zero(rob_mod.dof_count);
    //std::cout<<"qd_ref: "<<std::endl;
    //std::cout<<_qd_ref.transpose()<<std::endl;
    qd_update.tail(rob_mod.dof_count-6) = _qd_ref;
    q_update = Q_cur + qd_update*dt;            // for inverse kinematics control
    //q_update = qd_update;                     // for direct joint control

    /*std::cout<<"dt: "<<dt<<std::endl;
    std::cout<<"After integration: "<<std::endl;
    std::cout<<q_update.transpose()<<std::endl;*/

    robot1->jnt_lmtCheck(q_update);
    std::cout<<"After limit check: "<<std::endl;
    std::cout<<q_update.transpose()<<std::endl;

    gen_func.end_block("update_q");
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

    std::cout<<"CG acc: "<<(ctrl_u-u_dt)/dt<<std::endl;
    if(std::abs((ctrl_u-u_dt)/dt)>10.0)
    {
        esh_struct->traj_count = esh_struct->traj_count+1;
        double X = (1.25e-4*esh_struct->traj_count)-2.5;
        std::cout<<"New ctrl_u: "<<u_dt-((1/(1+exp(X)))*ctrl_u)<<std::endl;
    }
    else
    {
        esh_struct->traj_count = 0;
    }

    u_dt = ctrl_u;

    esh_struct->cmd_vel.setZero(3);
    esh_struct->cmd_vel(0) = edp_fb(0)*(std::abs(ctrl_u));    // -0.5 for fwd 0.75 for left and right side fall
    esh_struct->cmd_vel(1) = edp_fb(1)*(std::abs(ctrl_u));    // -0.5 for fwd
    esh_struct->cmd_vel(2) = -1*(std::abs(ctrl_u));
}

void controlled_fall_mod::eshaping_ctrl_struct()
{
    gen_func.start_block("eshaping control structure");

    esh_struct->fxd_body.clear();
    esh_struct->torso_Ort.clear();

    esh_struct->fxd_body.push_back(rob_mod.GetBodyId("l_sole"));
    esh_struct->fxd_body.push_back(rob_mod.GetBodyId("r_sole"));

    for(unsigned int j=0; j<3; j++)
    {
        //if(j==2)
        //esh_struct->torso_Ort.push_back(j);
    }
    energy_step->eshaping_init(esh_struct->fxd_body,esh_struct->torso_Ort,K);
    gen_func.end_block("eshaping control structure");    
}

bool controlled_fall_mod::eshaping_eval()
{
    gen_func.start_block("eshaping evaluation");
    double mass_pend, ctrl_u, rd, a_max, rmp_dt, max_red;
    unsigned int sim_cnt = 1;
    bool eval_res = false;
    mass_pend = rob_mass;
    ctrl_u = 0;
    max_red = 0.65;
    a_max = -10.0;
    rmp_dt = 0.1;
    rd = 0;

    // Time limit for control input u is not implemented yet
    Vector3d x_inst(0.0,0.0,0.0);
    Vector3d xd_inst(0.0,0.0,0.0);

    x_inst(0) = Qd_sense(4);
    x_inst(1) = Q_sense(4); x_inst(2) = robCOM(2);

    ecl::Array<double> t_set(2);
    ecl::Array<double> y_set(2);
    t_set << 0, rmp_dt;
    y_set << 0, (a_max*dt)*(rmp_dt/dt);
    ecl::CubicSpline sim_u = ecl::CubicSpline::ContinuousDerivatives(t_set,y_set,0,a_max);
    std::cout<<"sim_u: "<<sim_u(0.03)<<std::endl;
    unsigned int loop_cnt = (rmp_dt+0.2)/dt;
    std::cout<<"loop count: "<<loop_cnt<<std::endl;
    for(unsigned int k=0; k<loop_cnt; k++)
    {
        if(sim_cnt*dt<=rmp_dt)
        ctrl_u = sim_u(sim_cnt*dt);
        else
            ctrl_u = sim_u(rmp_dt);

        //std::cout<<"ctrl_u: "<<ctrl_u<<std::endl;
        tip_mod->update_state(x_inst);
        tip_mod->TIP_dynamics(ctrl_u,resCF,xd_inst,rd);
        x_inst = x_inst + xd_inst*dt;
        sim_cnt = sim_cnt + 1;

        if(x_inst(1)>=0.55)
        {
            double red_ratio = 0;
            red_ratio = (robCOM(2)-x_inst(2))/(robCOM(2)-max_red);
            std::cout<<"red ratio: "<<red_ratio<<std::endl;
            if(red_ratio>=0.45)
                eval_res = true;
            else
                eval_res = false;
            std::cout<<"approx tip state: "<<x_inst.transpose()<<std::endl;
            break;
        }
    }
    std::cout<<"approx tip state: "<<x_inst.transpose()<<std::endl;
    if(x_inst(1)<0.55)
        eval_res = true;
    return (eval_res);
    gen_func.end_block("eshaping evaluation");
}

void controlled_fall_mod::stepping_input()
{
    gen_func.start_block("stepping input");
    Vector3d cap_point(0.0,0.0,0.0), Lleg_pos(0.0,0.0,0.0), Rleg_pos(0.0,0.0,0.0), relPos(0.0,0.0,0.0);
    Vector3d Leg_final_pos(0.0,0.0,0.0), pos_diff(0.0,0.0,0.0);
    MatrixXd rob_supPolyg;
    bool st_dist = false;
    rob_supPolyg = MatrixXd::Zero(4,3);
    rob_supPolyg = robot1->Get_SupPolygon(Q_sense,"inner");
    robot1->compute_capPoint(CoG_vel,rob_ht,cap_point);
    std::cout<<"Capture Point: "<<cap_point.transpose()<<std::endl;
    cap_point << 0.3,0.25,0.0;
    double y_max, y_min;
    y_max = rob_supPolyg.col(1).maxCoeff(); y_min = rob_supPolyg.col(1).minCoeff();
    if((cap_point(1)<=y_max)&&(cap_point(1)>y_min))
        st_dist = 1;

    Lleg_pos = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("l_sole"),relPos,true);
    Rleg_pos = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("r_sole"),relPos,true);

    double eucl_Lleg, eucl_Rleg;

    robot1->eucl_distance(cap_point,Lleg_pos,eucl_Lleg);
    robot1->eucl_distance(cap_point,Rleg_pos,eucl_Rleg);

    step_struct->fxd_body.clear();
    step_struct->mv_body.clear();
    step_struct->pos_ref.clear();

    if(st_dist)
    {
        step_struct->mv_body.push_back(rob_mod.GetBodyId("l_sole"));
        step_struct->fxd_body.push_back(rob_mod.GetBodyId("r_sole"));
        step_struct->pos_ref.push_back(Lleg_pos);
    }
    else if(eucl_Lleg<=eucl_Rleg)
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
    pos_diff = cap_point - step_struct->pos_ref[0];
    for(unsigned int i=0; i<3; i++)
    {
        //if(std::abs(pos_diff(i))<=step_struct->max_step(i))
            Leg_final_pos(i) = step_struct->pos_ref[0](i) + pos_diff(i);
        /*else
            Leg_final_pos(i) = step_struct->pos_ref[0](i) + step_struct->max_step(i)*robot1->Sign(pos_diff(i));
        if((st_dist)&&(i==1))
            Leg_final_pos(i) = step_struct->pos_ref[0](1);*/

        if(i==2)
        {
            step_struct->pos_ref.push_back(((Leg_final_pos-step_struct->pos_ref[0])/2)+step_struct->pos_ref[0]);
            step_struct->pos_ref[1](2) = step_struct->max_step(2);
            Leg_final_pos(2) = 0.0;
            step_struct->pos_ref.push_back(Leg_final_pos);
        }
    }
    gen_func.end_block("stepping input");
}

void controlled_fall_mod::stepping_ctrl_struct()
{
    gen_func.start_block("stepping control structure");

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

void controlled_fall_mod::pid_set_caller(const unsigned int &_bodyID, const unsigned int &_setID)
{
    std::string _body_name;
    _body_name = rob_mod.GetBodyName(_bodyID);
    custom_srvs::set_pid set_pid_srv;

    VectorXd p_vec, i_vec, d_vec, temp_p, temp_i, temp_d;
    temp_p = VectorXd::Zero(rob_mod.dof_count-6);
    temp_i = temp_p;
    temp_d = temp_p;
    VectorXd sInd = VectorXd::Zero(6);
    sInd << 0,6,12,15,22,24;

    MatrixXd pid_mat;
    pid_mat = MatrixXd::Zero(pid_ini.rows(),pid_ini.cols());
    if(_setID==0)
        pid_mat = pid_ini;
    else
        pid_mat = pid_fall;

    temp_p = pid_mat.row(0);
    temp_i = pid_mat.row(1);
    temp_d = pid_mat.row(2);

    if(_body_name=="LSoftHand")
    {
        set_pid_srv.request.chain = "Larm";
        p_vec.resize(7);
        i_vec = p_vec;
        d_vec = p_vec;
        p_vec = temp_p.segment(15,7);
        i_vec = temp_i.segment(15,7);
        d_vec = temp_d.segment(15,7);

    }
    else if(_body_name=="RSoftHand")
    {
        set_pid_srv.request.chain = "Rarm";
        p_vec.resize(7);
        i_vec = p_vec;
        d_vec = p_vec;
        p_vec = temp_p.segment(24,7);
        i_vec = temp_i.segment(24,7);
        d_vec = temp_d.segment(24,7);
    }
    else if(_body_name=="l_sole")
    {
        set_pid_srv.request.chain = "Lleg";
        p_vec.resize(6);
        i_vec = p_vec;
        d_vec = p_vec;
        p_vec = temp_p.segment(0,6);
        i_vec = temp_i.segment(0,6);
        d_vec = temp_d.segment(0,6);
    }
    else if(_body_name=="r_sole")
    {
        set_pid_srv.request.chain = "Rleg";
        p_vec.resize(6);
        i_vec = p_vec;
        d_vec = p_vec;
        p_vec = temp_p.segment(6,6);
        i_vec = temp_i.segment(6,6);
        d_vec = temp_d.segment(6,6);
    }
    else if(_body_name=="Waist")
    {
        set_pid_srv.request.chain = "Torso";
        p_vec.resize(3);
        i_vec = p_vec;
        d_vec = p_vec;
        p_vec = temp_p.segment(12,3);
        i_vec = temp_i.segment(12,3);
        d_vec = temp_d.segment(12,3);
    }
    else
    {
        set_pid_srv.request.chain = "Neck";
        p_vec.resize(2);
        i_vec = p_vec;
        d_vec = p_vec;
        p_vec = temp_p.segment(22,2);
        i_vec = temp_i.segment(22,2);
        d_vec = temp_d.segment(22,2);
    }
    for(unsigned int k=0; k<p_vec.size(); k++)
    {
        set_pid_srv.request.p_val.push_back(p_vec(k));
        set_pid_srv.request.i_val.push_back(i_vec(k));
        set_pid_srv.request.d_val.push_back(d_vec(k));
    }
    set_pid_client.call(set_pid_srv);
    std::cout<<"Set PID response: "<<set_pid_srv.response.value_set<<std::endl;
}

void controlled_fall_mod::pid_initialize()
{
    std::string lnk_names[] = {"l_sole","r_sole","LSoftHand","RSoftHand","Waist","NeckYawj"};
    unsigned int l_size = 6;
    unsigned int bodyID = 0;
    for(unsigned int j=0; j<l_size; j++)
    {
        bodyID = rob_mod.GetBodyId(lnk_names[j].c_str());
        pid_set_caller(bodyID,0);
    }
}
