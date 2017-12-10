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
    if(traj_time>=step_dat->step_time+0.05)
    {
        traj_time = step_dat->step_time;
        step_dat->Kp = 0;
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

/*void Energy_Stepping::control_endEff(const std::vector<unsigned int> &_fxd_body, const std::vector<unsigned int> &_mv_body,
                                     const double &_step_time, const double &_Kp, const double &_Kd, const double &_Keff,
                                     const double &_current_time, const unsigned int &_resCF, VectorXd &_qd_endEff)
{
    gen_func.start_block("END EFFECTOR CONTROL");
    unsigned int n_endEff = _mv_body.size();
    //std::cout<<"Activate end-effector control: "<<act_effctrl<<std::endl;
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
    tempK = tempK*(_Kp*((-1.2*_current_time)/(-1.2-_current_time+1)));
    MatrixXd Kgain;
    Kgain = tempK.asDiagonal();
    tempD = tempD*_Kd;
    MatrixXd Dgain;
    Dgain = tempD.asDiagonal();

    MatrixXd Keff_gain;
    tempKeff = tempKeff*_Keff;
    Keff_gain = tempKeff.asDiagonal();

    // Initialization of the variables
    J_eff = MatrixXd::Zero((3+nOrt)*n_endEff,robMod_strat.dof_count);
    //_Jeff = MatrixXd::Zero((3+nOrt)*n_endEff,robMod_strat.dof_count);
    pi_J_eff = MatrixXd::Zero(robMod_strat.dof_count,(3+nOrt)*n_endEff);
    //_pi_Jeff = MatrixXd::Zero(robMod_strat.dof_count,(3+nOrt)*n_endEff);
    eff_ort_err = VectorXd::Zero(3);
    eff_vel_ref = VectorXd::Zero((3+nOrt)*n_endEff);
    eff_pose_err = VectorXd::Zero((3+nOrt)*n_endEff);
    eff_vel_err = VectorXd::Zero((3+nOrt)*n_endEff);
    eff_vel_cur = VectorXd::Zero(6);

    tempV =VectorXd::Zero(6);

    for(unsigned int j=0;j<n_endEff;j++)
    {
        std::cout<<"End Effector: "<<endEff_cData[j].lnk_name<<std::endl;
        eff_pos_cur = CalcBodyToBaseCoordinates(robMod_strat,Qs_ref,endEff_cData[j].body_ID,
                                                body_loc_pos,true);
        eff_vel_cur = CalcPointVelocity6D(robMod_strat,Qs_ref,Qds_ref,endEff_cData[j].body_ID,
                                          body_loc_pos,true);
        eff_Ort_cur = CalcBodyWorldOrientation(robMod_strat,Qs_ref,endEff_cData[j].body_ID,true).transpose();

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

        tempJ = MatrixXd::Zero(6,robMod_strat.dof_count);
        CalcPointJacobian6D(robMod_strat,Qs_ref,endEff_cData[j].body_ID,body_loc_pos,tempJ,true);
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

            J_eff.block(j*(3+nOrt),0,(3+nOrt),robMod_strat.dof_count) = tempJ;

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
            J_eff.block(nOrt+(j*(3+nOrt)),0,3,robMod_strat.dof_count) = tempJ.block(3,0,3,robMod_strat.dof_count);
        }

        eff_pose_err.segment(j*(3+nOrt),3+nOrt) = tempP;
        eff_vel_err.segment(j*(3+nOrt),3+nOrt) = eff_vel_ref.segment(j*(3+nOrt),3+nOrt) - tempV;

    }
    pi_J_eff = robot_st->Get_pseudoInverse(J_eff);
    //eff_pose_desVel << 0.05,0.05,0.1,0.1,0.1,0.05,0.05,0.1,0.1,0.1;
    std::cout<<"eff desired velocity: "<<des_endEff_vel.transpose()<<std::endl;
    std::cout<<"eff pose error: "<<eff_pose_err.transpose()<<std::endl;
    std::cout<<"eff vel error: "<<eff_vel_err.transpose()<<std::endl;
    std::cout<<"gain vector: "<<tempK.transpose()<<std::endl;
    std::cout<<"Keff vector: "<<tempKeff.transpose()<<std::endl;
    //std::cout<<"pseudo inverse of J:"<<std::endl;
    //std::cout<<pi_J_eff<<std::endl;
    //_pi_Jeff = pi_J_eff;
   //_Jeff = J_eff;

    des_endEff_vel = des_endEff_vel*((-1.2*_current_time)/(-1.2-_current_time+1));
    //eff_vel_err = eff_vel_err*((-1.2*current_time)/(-1.2-current_time+1));

    if((_resCF==1)&&(act_effctrl==1))
    {
        _qd_endEff = pi_J_eff*((Keff_gain*des_endEff_vel) + (Kgain*eff_pose_err) + (Dgain*eff_vel_err));
        std::cout<<_qd_endEff.transpose()<<std::endl;
    }
    gen_func.end_block("End Effector Control");
}

void Energy_Stepping::endEff_desPos(const Matrix3d &Base_Ort_Mat, const Vector3d &waist_cur, const Vector3d &endEff_cur,
                                    const unsigned int &eff_ID, Vector3d &endEff_tgt, Vector3d &vel_cmd)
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

void Energy_Stepping::endEff_OrtCtrl()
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
        curr_effPos = CalcBodyToBaseCoordinates(robMod_strat,Qs_ref,linkId,loc_Pos,true);
        Matrix3d curr_Rot;
        curr_Rot = CalcBodyWorldOrientation(robMod_strat,Qs_ref,linkId,true);

        cur_normV = CalcBodyToBaseCoordinates(robMod_strat, Qs_ref, linkId, loc_PosX, true) - curr_effPos;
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

void Energy_Stepping::endEff_PosRef(const std::string &link_name, const Vector3d &CoG_vel, Vector3d &Pos_ref)
{
    Vector3d pt_Shldr(0.0,0.0,0.0), pt_Hand(0.0,0.0,0.0), pt_Foot(0.0,0.0,0.0), loc_pos(0.0,0.0,0.0);
    double ang1, ang2, max_len;
    std::cout<<"link name: "<<link_name<<std::endl;
    // right hand max length
    if(link_name=="RSoftHand")
    {
        pt_Shldr = CalcBodyToBaseCoordinates(robMod_strat,Qs_ref,robMod_strat.GetBodyId("RShr"),loc_pos,true);
        pt_Hand = CalcBodyToBaseCoordinates(robMod_strat,Qs_ref,robMod_strat.GetBodyId("RSoftHand"),loc_pos,true);
        pt_Foot = CalcBodyToBaseCoordinates(robMod_strat,Qs_ref,robMod_strat.GetBodyId("RLowLeg"),loc_pos,true);
        max_len = rarm_len;
    }
    else if(link_name=="LSoftHand")
    {
        pt_Shldr = CalcBodyToBaseCoordinates(robMod_strat,Qs_ref,robMod_strat.GetBodyId("LShr"),loc_pos,true);
        pt_Hand = CalcBodyToBaseCoordinates(robMod_strat,Qs_ref,robMod_strat.GetBodyId("LSoftHand"),loc_pos,true);
        pt_Foot = CalcBodyToBaseCoordinates(robMod_strat,Qs_ref,robMod_strat.GetBodyId("LLowLeg"),loc_pos,true);
        max_len = larm_len;
    }

    // Maximum Energy Reduction Contact
    Vector3d Sh_vec(0.0,0.0,0.0), norm_Sh(0.0,0.0,0.0), Sh_Ft_vec(0.0,0.0,0.0), Vel_vec(0.0,0.0,0.0), normal_Sh(0.0,0.0,0.0);
    Sh_vec = pt_Hand - pt_Shldr;
    Sh_Ft_vec = pt_Foot - pt_Shldr;
    normal_Sh = Sh_vec.cross(Sh_Ft_vec);
    norm_Sh = Sh_vec/Sh_vec.norm();
    robot_st->Planar_angle(Sh_vec,Sh_Ft_vec,normal_Sh,1,ang1);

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
    robot_st->Planar_angle(Vel_vec,Sh_Ft_vec,normal_Vel,1,ang2);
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

void Energy_Stepping::max_endEffPos()
{
    VectorXd q_loc = VectorXd::Zero(robMod_strat.dof_count);
    std::string right_endEff[] = {"r_foot_upper_left_link","base_link","RShr","RSoftHand"};
    Vector3d pt1(0.0,0.0,0.0), pt2(0.0,0.0,0.0), loc_pos(0.0,0.0,0.0);
    q_loc<< 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            -0.05, 0.0, -0.50, 1.0, -0.45, 0.05,
            0.05, 0.0, -0.50, 1.0, -0.45, -0.05,
            0.0, 0.1, 0.0, 0.0, 0.0, 0.0,
            -0.15, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.15,
            0.0, 0.0, 0.0;

    // right hand max length
    pt1 = CalcBodyToBaseCoordinates(robMod_strat,q_loc,robMod_strat.GetBodyId("RShr"),loc_pos,true);
    pt2 = CalcBodyToBaseCoordinates(robMod_strat,q_loc,robMod_strat.GetBodyId("RSoftHand"),loc_pos,true);
    robot_st->eucl_distance(pt1,pt2,rarm_len);
    std::cout<<"pt1: "<<pt1.transpose()<<std::endl;
    std::cout<<"pt2: "<<pt2.transpose()<<std::endl;
    std::cout<<"right arm length: "<<rarm_len<<std::endl;

    // left hand max length
    pt1 = CalcBodyToBaseCoordinates(robMod_strat,q_loc,robMod_strat.GetBodyId("LShr"),loc_pos,true);
    pt2 = CalcBodyToBaseCoordinates(robMod_strat,q_loc,robMod_strat.GetBodyId("LSoftHand"),loc_pos,true);
    robot_st->eucl_distance(pt1,pt2,larm_len);
    std::cout<<"pt1: "<<pt1.transpose()<<std::endl;
    std::cout<<"pt2: "<<pt2.transpose()<<std::endl;
    std::cout<<"left arm length: "<<larm_len<<std::endl;
}*/