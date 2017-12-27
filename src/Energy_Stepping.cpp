//
// Created by rajesh on 15/11/17.
//

#include <Energy_Stepping.h>

Energy_Stepping::Energy_Stepping(Model &_model0, const VectorXd &q0, const VectorXd &qd0)
{
    robMod_strat = _model0;
    Qs_ref = q0;
    Qds_ref = qd0;

    update_esh = false;
    step_gen_traj = false;
    step_traj_count = 0;
    robot_st = new Robot_Model(robMod_strat,Qs_ref,Qds_ref);
    cubic_func = new Cubic_Func(robMod_strat.dof_count-6,3);
    esh_dat = new e_shaping[1];
    step_dat = new step_edp[1];

    step_dat->traj_count = 0;
}

Energy_Stepping::~Energy_Stepping()
{

}

void Energy_Stepping::Q_update(const VectorXd &q_inst, const VectorXd &qd_inst)
{
    Qs_ref = q_inst;
    Qds_ref = qd_inst;
    VectorXd Qdds_ref = VectorXd::Zero(robMod_strat.dof_count);
    UpdateKinematics(robMod_strat,Qs_ref,Qds_ref,Qdds_ref);
}

void Energy_Stepping::eshaping_init(const std::vector<unsigned int> &_fxd_body,
                                    const std::vector<unsigned int> &_torso_Ort, const double &_K)
{
    gen_func.start_block("eshaping initialization");

    for(unsigned int i=0; i<_fxd_body.size(); i++)
    {
        esh_dat->fxd_body.push_back(_fxd_body[i]);
    }

    for(unsigned int j=0; j<_torso_Ort.size(); j++)
    {
     esh_dat->torso_Ort.push_back(_torso_Ort[j]);
    }
    esh_dat->K = _K;
    gen_func.end_block("eshaping initialization");
}

void Energy_Stepping::eshaping_control(const std::vector<unsigned int> &_fxd_body, const Vector3d &_des_vel,
                                       MatrixXd &_Na, VectorXd &_q_update)
{
    gen_func.start_block("Energy Shaping Control");

    esh_dat->des_vel = _des_vel;

    MatrixXd Ja, pGF, Iden, Na;
    VectorXd ref_vel;

    robot_st->Get_pseudo_footCOG(esh_dat->torso_Ort,Qs_ref,Ja,pGF);

    Iden = MatrixXd::Identity(Qs_ref.size(),Qs_ref.size());
    Na = MatrixXd::Identity(Qs_ref.size(),Qs_ref.size());
    Na = Iden - pGF*Ja;

    _Na = MatrixXd::Zero(Na.rows(),Na.cols());
    _Na = Na;

    ref_vel = VectorXd::Zero(Ja.rows());
    _q_update = VectorXd::Zero(Qs_ref.size());

    unsigned int nCog_ind = Ja.rows()-(6*esh_dat->fxd_body.size() + esh_dat->torso_Ort.size());
    ref_vel.tail(nCog_ind) = _des_vel.tail(nCog_ind);

     std::cout<<"Reference velocity: "<<ref_vel.transpose()<<std::endl;
    _q_update = robot_st->Get_pseudoInverse(Ja)*ref_vel;

    gen_func.end_block("Energy Shaping Control");
}

void Energy_Stepping::cart_traj_gen()
{
    gen_func.start_block("cartesian trajectory");

    std::vector<double> time_vec;
    double leg_traj_Dt = step_dat->step_time;

    time_vec.clear();
    time_vec.push_back(0);
    time_vec.push_back(leg_traj_Dt/2);
    time_vec.push_back(leg_traj_Dt);
    cubic_func->gen_cubic_cart_via(time_vec,step_dat->pos_ref,robMod_strat.GetBodyName(step_dat->mv_body[0]));

    gen_func.end_block("cartesian trajectory");
}

void Energy_Stepping::cart_pose_err(const Vector3d &_Ml_des, const Vector3d &_Ml_des_vel, VectorXd &_pose_err, VectorXd &_vel_err)
{
    gen_func.start_block("cartesian pose error");
    Matrix3d Ml_ort_cur;
    Ml_ort_cur.setZero();

    VectorXd Ml_vel_cur;
    Vector3d Ml_cur(0.0,0.0,0.0), body_loc_pos(0.0,0.0,0.0), Ml_ort_err(0.0,0.0,0.0);

    Ml_vel_cur = VectorXd::Zero(6);

    Ml_cur = CalcBodyToBaseCoordinates(robMod_strat,Qs_ref,step_dat->mv_body[0],body_loc_pos,true);
    Ml_ort_cur = CalcBodyWorldOrientation(robMod_strat,Qs_ref,step_dat->mv_body[0],true).transpose();
    Ml_vel_cur = CalcPointVelocity6D(robMod_strat,Qs_ref,Qds_ref,step_dat->mv_body[0],body_loc_pos,true);

    std::cout<<"Fixed leg: "<<CalcBodyToBaseCoordinates(robMod_strat,Qs_ref,step_dat->fxd_body[0],body_loc_pos,true).transpose()<<std::endl;
    std::cout<<"Moving leg: "<<CalcBodyToBaseCoordinates(robMod_strat,Qs_ref,step_dat->mv_body[0],body_loc_pos,true).transpose()<<std::endl;


    std::cout<<"Q_sense: "<<std::endl;
    std::cout<<Qs_ref.transpose()<<std::endl;

    std::cout<<"Qd_sense: "<<std::endl;
    std::cout<<Qds_ref.transpose()<<std::endl;

    std::cout<<"Current pos: "<<Ml_cur.transpose()<<std::endl;
    std::cout<<"Desired pos: "<<_Ml_des.transpose()<<std::endl;

    Vector3d eul_ang;
    Quaterniond des_Ort_q(step_dat->des_Ort);
    eul_ang = des_Ort_q.toRotationMatrix().eulerAngles(0,1,2);
    std::cout<<"desired orientation: "<<eul_ang.transpose()<<std::endl;
    std::cout<<"rot mat: "<<std::endl;
    std::cout<<step_dat->des_Ort<<std::endl;

    robot_st->Get_Ort_err(Ml_ort_cur,step_dat->des_Ort,Ml_ort_err);
    std::cout<<"Orientation error: "<<Ml_ort_err.transpose()<<std::endl;

    _pose_err = VectorXd::Zero(6);
    _vel_err = VectorXd::Zero(6);
    _vel_err.tail(3) = _Ml_des_vel;
    _pose_err.tail(3) = _Ml_des - Ml_cur;
    _pose_err.head(3) = Ml_ort_err;

    std::cout<<"pose error: "<<_pose_err.transpose()<<std::endl;

    gen_func.end_block("cartesian pose error");
}

void Energy_Stepping::cart_stepping_init(const std::vector<unsigned int> &_fxd_body,
                                         const std::vector<unsigned int> &_mv_body,
                                         const std::vector<Vector3d> &_ref_pos, const double &_step_time,
                                         const double &_Kp, const double &_Kd)
{
    gen_func.start_block("cartesian stepping initialization");
    step_dat->fxd_body.clear();
    step_dat->mv_body.clear();
    step_dat->pos_ref.clear();
    for(unsigned int i=0; i<_fxd_body.size(); i++)
    {
        step_dat->fxd_body.push_back(_fxd_body[i]);
    }
    step_dat->mv_body.push_back(_mv_body[0]);
    for(unsigned int j=0; j<_ref_pos.size(); j++)
    {
        step_dat->pos_ref.push_back(_ref_pos[j]);
    }
    step_dat->step_time = _step_time;
    step_dat->Kp = _Kp;
    step_dat->Kd = _Kd;

    // desired orientation
    Matrix3d Ml_ort_cur, Ml_ort_des;
    Ml_ort_cur.setZero();
    Ml_ort_cur = CalcBodyWorldOrientation(robMod_strat,Qs_ref,step_dat->mv_body[0],true).transpose();
    Vector3d des_rpy(0.0,0.0,0.0);
    Ml_ort_des = robot_st->Get_des_Orientation(Ml_ort_cur,des_rpy);
    step_dat->des_Ort = Ml_ort_des;

    gen_func.end_block("cartesian stepping initialization");
}

void Energy_Stepping::cart_stepping_control(const double &_Kp, const double &_Kd, const double &_dt, bool &stop_ctrl, VectorXd &_qd_step)
{
    gen_func.start_block("cartesian stepping control");
    step_dat->traj_count = step_dat->traj_count + 1;
    double traj_time = step_dat->traj_count*_dt;
    if(traj_time>=step_dat->step_time+0.15)
    {
        traj_time = step_dat->step_time;
        step_dat->Kp = 0;
        step_dat->Kd = 0;
        stop_ctrl = true;
    }
    std::cout<<"traj time: "<<step_dat->traj_count*_dt<<std::endl;
    VectorXd Ml_pose_err, Ml_vel_cur, Ml_vel_des;
    Vector3d Ml_cur, Ml_des;
    Vector3d body_loc_pos(0.0,0.0,0.0), Ml_ort_err, Ml_des_vel(0.0,0.0,0.0);

    cubic_func->get_cart_traj(traj_time,robMod_strat.GetBodyName(step_dat->mv_body[0]),Ml_des,Ml_des_vel);
    cart_pose_err(Ml_des,Ml_des_vel,Ml_pose_err,Ml_vel_des);

    MatrixXd Kgain;
    Kgain = MatrixXd::Identity(step_dat->mv_body.size()*6,step_dat->mv_body.size()*6)*step_dat->Kp;
    MatrixXd Dgain;
    Dgain = MatrixXd::Identity(step_dat->mv_body.size()*6,step_dat->mv_body.size()*6)*step_dat->Kd;

    MatrixXd J_ml, pJ_ml ;
    J_ml = MatrixXd::Zero(6,robMod_strat.dof_count);
    pJ_ml = MatrixXd::Zero(robMod_strat.dof_count,6);
    CalcPointJacobian6D(robMod_strat,Qs_ref,step_dat->mv_body[0],body_loc_pos,J_ml,true);
    pJ_ml = robot_st->Get_pseudoInverse(J_ml);

    std::cout<<"desired velocity: "<<Ml_vel_des.transpose()<<std::endl;
   _qd_step = pJ_ml*((Kgain*Ml_pose_err) + Ml_vel_des);

    std::cout<<"Computed qd: "<<std::endl;
    std::cout<<_qd_step.transpose()<<std::endl;

    gen_func.end_block("cartesian stepping control");
}

void Energy_Stepping::joint_traj_gen()
{
    gen_func.start_block("joint trajectory generator");

    std::vector<Math::Vector3d> _body_pos;
    std::vector<Math::Vector3d> _target_pos;
    std::vector<unsigned int> _body_id;
    _body_id.push_back(step_dat->mv_body[0]);
    _body_id.push_back(step_dat->fxd_body[0]);
    Vector3d relPos(0.0,0.0,0.0), Ll_des(0.0,0.0,0.0), Ll_cur(0.0,0.0,0.0);

    VectorXd q_res1 = VectorXd::Zero(robMod_strat.dof_count);
    VectorXd q_res2 = VectorXd::Zero(robMod_strat.dof_count);
    std::vector<VectorXd> Q_stack;
    std::vector<double> time_stack;

    unsigned int nP = step_dat->pos_ref.size();

    if(!step_gen_traj)
    {
        for (unsigned int j = 0; j < nP-1; j++)
        {
            if(j==0)
            {
                Q_stack.push_back(Qs_ref);
                time_stack.push_back(0);
            }
            for(unsigned int i=0; i<step_dat->mv_body.size(); i++)
            {
                _body_id.push_back(step_dat->mv_body[i]);
                _body_pos.push_back(step_dat->pos_ref[j]);
                _target_pos.push_back(step_dat->pos_ref[j+1]);
            }
            for(unsigned int k=0; k<step_dat->fxd_body.size(); k++)
            {
                _body_id.push_back(step_dat->fxd_body[k]);
                _body_pos.push_back(CalcBodyToBaseCoordinates(robMod_strat, Qs_ref, _body_id[k], relPos, true));
                _target_pos.push_back(CalcBodyToBaseCoordinates(robMod_strat, Qs_ref, _body_id[k], relPos, true));
            }
            if(j==0)
                InverseKinematics(robMod_strat, Qs_ref, _body_id, _body_pos, _target_pos, q_res1, 1.0e-12, 0.1, 200);
            else
                InverseKinematics(robMod_strat, q_res1, _body_id, _body_pos, _target_pos, q_res2, 1.0e-12, 0.1, 200);

            _body_pos.clear();
            _target_pos.clear();
            _body_id.clear();

            if(j==0)
            {
                Q_stack.push_back(q_res1);
                time_stack.push_back(step_dat->step_time/2);
            }
            else
            {
                Q_stack.push_back(q_res2);
                time_stack.push_back(step_dat->step_time);
            }
        }
        cubic_func->gen_cubic_joint_via(time_stack,Q_stack);
        step_gen_traj = true;
    }
    gen_func.end_block("joint trajectory generator");
}

void Energy_Stepping::joint_stepping_control(const std::vector<unsigned int> &_fxd_body, const std::vector<unsigned int> &_mv_body,
                                             const std::vector<Vector3d> &_ref_pos, const double &_step_time, const double &_Kp,
                                             const double &_Kd, const double &_dt, const unsigned int &_resCF, VectorXd &_qd_step)
{
    gen_func.start_block("joint stepping control");
    Vector3d relPos(0.0,0.0,0.0);
    double inst_trajT = 0;
        step_traj_count = step_traj_count + 1;
        inst_trajT = step_traj_count * _dt;
        VectorXd _q_leg;
        _q_leg = VectorXd::Zero(_qd_step.size());
        if(inst_trajT<=step_dat->step_time)
        {
            cubic_func->get_joint_traj(inst_trajT,"",_q_leg,_qd_step);
        }
        else
        {
            _qd_step = VectorXd::Zero(_qd_step.size());
            _q_leg = VectorXd::Zero(_qd_step.size());
        }

    std::cout<<"Current position of leg: "<<(CalcBodyToBaseCoordinates(robMod_strat,Qs_ref,step_dat->mv_body[0],relPos,true)).transpose()<<std::endl;
    std::cout<<_qd_step.transpose()<<std::endl;

    gen_func.end_block("joint stepping control");
}

void Energy_Stepping::CG_ctrl(const std::vector<unsigned int> &_fxd_body, Vector3d &comp_pos, Vector3d &comp_vel,
                              VectorXd &qd_cog_ref)
{
    MatrixXd Jcog,Jcg_ns, Nsp;
    VectorXd tgtVel;
    comp_pos.setZero(3);
    comp_vel.setZero(3);
    std::vector<unsigned int> torsoInd;
    torsoInd.push_back(2);
    Jcog = MatrixXd::Zero(3,robMod_strat.dof_count);
    Vector3d cog_cur(0.0,0.0,0.0), cog_vel(0.0,0.0,0.0), refPos(0.05,0.05,1.02), refVel(0.0,0.0,0.0);
    double rob_Mass = 0.0, Kp = 2.5, Kd = 0.75;
    robot_st->Get_COG(Qs_ref,Qds_ref,rob_Mass,cog_cur);
    robot_st->Get_COG_Velocity(Qs_ref,Qds_ref,cog_vel);
    robot_st->Get_COG_Jacobian(Qs_ref,Jcog);
    comp_pos = cog_cur;
    comp_vel = Jcog*Qds_ref;
    //std::cout<<"CoG velocity check: "<<(Jcog*Qds_ref).transpose()<<std::endl;
    qd_cog_ref = VectorXd::Zero(Qs_ref.size());
    robot_st->Get_pseudo_footCOG(torsoInd,Qs_ref,Jcg_ns,Nsp);
    tgtVel = VectorXd::Zero(Nsp.cols());
    if(std::abs(refPos(0)-cog_cur(0))<=0.01)
        tgtVel(13) = 0.0;
    else
        tgtVel(13) = Kp*(refPos(0)-cog_cur(0));

    if(std::abs(refPos(1)-cog_cur(1))<=0.01)
        tgtVel(14) = 0.0;
    else
        tgtVel(14) = Kp*(refPos(1)-cog_cur(1));

    if(std::abs(refPos(2)-cog_cur(2))<=0.01)
        tgtVel(15) = 0.0;
    else
        tgtVel(15) = Kp*(refPos(2)-cog_cur(2));

    //tgtVel.tail(3) = (Kp*(refPos-cog_cur) + Kd*(refVel-cog_vel));
    qd_cog_ref = robot_st->Get_pseudoInverse(Jcg_ns)*tgtVel;
    std::cout<<"CG_ctrl velocity: "<<qd_cog_ref.transpose()<<std::endl;
    //std::cout<<"Velocity gains: "<<(Kp*(refPos-cog_cur) + Kd*(refVel-cog_vel)).transpose()<<std::endl;
    torsoInd.clear();
}

