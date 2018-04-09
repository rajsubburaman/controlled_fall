//
// Created by rajesh on 24/11/17.
//
#include<Energy_Dist_PolyH.h>

Energy_Dist_PolyH::Energy_Dist_PolyH(Model &_model0, const VectorXd &q0, const VectorXd &qd0)
{
    robMod_edp = _model0;
    Qe_ref = q0;
    Qde_ref = qd0;

    update_edp = false;
    edp_gen_traj = false;
    edp_traj_count = 0;
    up_ang_th = 0.7;   // 0.9 fwd 0.55
    f_ang_th = 0.8;    // 1.0 fwd 0.65
    robot_edp = new Robot_Model(robMod_edp,Qe_ref,Qde_ref);
    cubic_func = new Cubic_Func(robMod_edp.dof_count-6,3);
    edp_dat = new energy_dist[2];
    edp_dat[0].traj_count = 1;
    opt_con_struct = new optConParam[1];
    opt_con_struct[0].con_param_received = false;
    int_Quat_dt.setZero(4);
}

Energy_Dist_PolyH::~Energy_Dist_PolyH()
{

}

void Energy_Dist_PolyH::Q_update(const VectorXd &q_inst, const VectorXd &qd_inst)
{
    Qe_ref = q_inst;
    Qde_ref = qd_inst;
    VectorXd Qdde_ref = VectorXd::Zero(robMod_edp.dof_count);
    UpdateKinematics(robMod_edp,Qe_ref,Qde_ref,Qdde_ref);
}

void Energy_Dist_PolyH::energy_dist_init(const double &n_endEff,
                                         const std::vector<unsigned int> &_fxd_body,
                                         const std::vector<unsigned int> &_mv_body,
                                         const std::vector<unsigned int> &_mvback_ID,
                                         const std::vector<double> &_h_crad,
                                         const double &_traj_time, const double &_Kp, const double &_Kd,
                                         const unsigned int &_primary_refID, const Vector3d &_plane_ref,
                                         const Vector3d &_offset_pos, const Vector4d &_fall_ang,
                                         const unsigned int &_eff_ind)
{
    std::cout<<"End Effector: "<<_eff_ind<<std::endl;
    
    edp_dat[0].n_endEff = n_endEff;
    edp_dat[0].fall_ang = _fall_ang;
    edp_dat[0].freeze_posref = false;
    edp_dat[_eff_ind].quat_dt << 0.0,0.0,0.0,0.0;
    eff_posref_set = false;
    
    unsigned int minInd;
    edp_dat[0].fall_ang.array().abs().minCoeff(&minInd);    

    
    switch (minInd)
    {
        case 0:	    
            edp_dat[_eff_ind].polyg_Axis = "Y";
            edp_dat[_eff_ind].norm_cmp << 1.0,0.0,0.0;
            edp_dat[_eff_ind].normV <<0.0,1.0,0.0;
            edp_dat[0].ort_NormX <<0.707,0.0,0.707;
	    if(robMod_edp.GetBodyName(_mv_body[0])=="LSoftHand")
            edp_dat[0].ort_NormY <<0.26,-0.96,0.0;
	    else
	    edp_dat[0].ort_NormY <<-0.2,-0.8,0.0;  
            break;
        case 1:
            edp_dat[_eff_ind].polyg_Axis = "X";
            edp_dat[_eff_ind].norm_cmp << 0.0,1.0,0.0;
            edp_dat[_eff_ind].normV <<-1.0,0.0,0.0;
            edp_dat[0].ort_NormX <<0.4,0.0,0.6;
            edp_dat[0].ort_NormY <<1.0,0.0,0.0;
            break;
        case 2:	  
	    edp_dat[_eff_ind].polyg_Axis = "Y";
            edp_dat[_eff_ind].norm_cmp << -1.0,0.0,0.0;
            edp_dat[_eff_ind].normV <<0.0,-1.0,0.0;
	    if(_eff_ind==0)
	    {	   
            edp_dat[_eff_ind].ort_NormX <<0.4,0.0,0.6;
            edp_dat[_eff_ind].ort_NormY <<0.6,0.4,0.0;	 
	    }
	    else if(_eff_ind==1)
	    {
            edp_dat[_eff_ind].ort_NormX <<0.0,0.0,1.0;
            edp_dat[_eff_ind].ort_NormY <<0.0,1.0,0.0;
	    }	  
            break;
        case 3:
            edp_dat[_eff_ind].polyg_Axis = "X";
            edp_dat[_eff_ind].norm_cmp << 0.0,-1.0,0.0;
            edp_dat[_eff_ind].normV <<1.0,0.0,0.0;
            edp_dat[0].ort_NormX <<0.4,0.0,0.6;
            edp_dat[0].ort_NormY <<-1.0,0.0,0.0;
            break;
        default:
	    std::cout<<"No valid fall case selected !!!"<<std::endl;
            break;
    }    
 

    edp_dat[_eff_ind].fxd_body.clear();
    edp_dat[_eff_ind].mv_body.clear();
    edp_dat[_eff_ind].h_crad.clear();
    edp_dat[_eff_ind].mvback_ID.clear();

    for(unsigned int j=0; j<_fxd_body.size();j++)
    {
        edp_dat[_eff_ind].fxd_body.push_back(_fxd_body[j]);
    }
    for(unsigned int j=0; j<_mv_body.size(); j++)
    {
        edp_dat[_eff_ind].mv_body.push_back(_mv_body[j]);
        if(_h_crad.size()==_mv_body.size())
            edp_dat[_eff_ind].h_crad.push_back(_h_crad[j]);
    }
    for(unsigned int k=0; k<_mvback_ID.size(); k++)
    {
        edp_dat[_eff_ind].mvback_ID.push_back(_mvback_ID[k]);
    }

    edp_dat[_eff_ind].plane_ref = _plane_ref;
    edp_dat[_eff_ind].traj_time = _traj_time;
    edp_dat[0].interp_time = 0;
    edp_dat[_eff_ind].Kp = _Kp;
    edp_dat[_eff_ind].Kd = _Kd;
    edp_dat[_eff_ind].primary_refID = _primary_refID;
    edp_dat[_eff_ind].offset_pos = _offset_pos;
    
    std::cout<<"After Orientation intialization (after)!!"<<std::endl;
    std::cout<<edp_dat[0].ort_NormX.transpose()<<std::endl;
    std::cout<<edp_dat[0].ort_NormY.transpose()<<std::endl;
    std::cout<<edp_dat[1].ort_NormX.transpose()<<std::endl;
    std::cout<<edp_dat[1].ort_NormY.transpose()<<std::endl;
}

void Energy_Dist_PolyH::edist_init_ctrl_struct(const unsigned int &_fall_dir, const Vector3d &_cg_pos, const Vector3d &_cg_acc)
{
    gen_func.start_block("edist init ctrl struct");
        unsigned int n_endEff, nCtrl_body;
        n_endEff = edp_dat[0].n_endEff;
        nCtrl_body = edp_dat[0].mv_body.size();
        Vector3i _Ort_seq(0,0,0);
        Vector3d rpy(0.0,0.0,0.0), waist_curPos(0.0,0.0,0.0), eff_loc_Pos(0.0,0.0,0.0);

        std::vector<Matrix3d> eff_curOrt;
        std::vector<Vector3d> eff_curPos;
        std::vector<Vector3d> eff_vel_cmd;
        edp_dat[0].fall_dir = _fall_dir;

        edp_dat[0].rot_plane_ang << 1.57, 1.4, 1.57, 1.4;

        VectorXd end_Eff_refVel;
        unsigned int nOrt;
        for(unsigned int i=0;i<n_endEff;i++)
        {
            edp_dat[i].primary_ref = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,edp_dat[i].primary_refID,eff_loc_Pos,true);
            _Ort_seq<<1,1,1;
            for(unsigned int j=0; j<edp_dat[i].mv_body.size(); j++)
            {
                if(j==0)
                    eff_curOrt.push_back(CalcBodyWorldOrientation(robMod_edp,Qe_ref,edp_dat[i].mv_body[0],true).transpose());
                eff_curPos.push_back(CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,edp_dat[i].mv_body[j],eff_loc_Pos,true));
            }

            endEff_OrtCtrl(i,_fall_dir,edp_dat[i].mv_body,edp_dat[i].des_Ort);
            std::cout<<"Orientation reference: "<<edp_dat[i].des_Ort[0]<<std::endl;
            sel_Ort(edp_dat[i].Ort_ind_ctrl,_Ort_seq);
            nOrt = edp_dat[i].Ort_ind_ctrl.size();
            waist_curPos = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,robMod_edp.GetBodyId("Waist"),eff_loc_Pos,true);
            endEff_desPos(waist_curPos,eff_curPos,i,_cg_pos,_cg_acc,edp_dat[i].pos_ref,eff_vel_cmd);

            if(end_Eff_refVel.size()==0)
                end_Eff_refVel = VectorXd::Zero((3+nOrt+(nCtrl_body-1)*3)*n_endEff);
            for(unsigned int k=0;k<nCtrl_body;k++)
            {
                end_Eff_refVel.segment(i*(3+nOrt)+nOrt+(k*3),3) = eff_vel_cmd[k];
            }
            eff_curOrt.clear();
            eff_curPos.clear();
            eff_vel_cmd.clear();
        }
        std::cout<<"end effector ref velocity: "<<std::endl;
        std::cout<<end_Eff_refVel.transpose()<<std::endl;
    gen_func.end_block("edist init ctrl struct");
}

void Energy_Dist_PolyH::edist_update_ctrl_struct(bool &_eff_posref_set, bool &_opt_con_recev, const double &_opt_Xpos, const Vector2d &_opt_attack_angles, const Vector3d &_cg_pos, const Vector3d &_cg_acc, double &_edp_fb_angle)
{
    gen_func.start_block("update control structure");

    unsigned int n_endEff, nCtrl_body;
    n_endEff = edp_dat[0].n_endEff;
    nCtrl_body = edp_dat[0].mv_body.size();
    Vector3i _Ort_seq(0,0,0);
    Vector3d rpy(0.0,0.0,0.0), waist_curPos(0.0,0.0,0.0), eff_loc_Pos(0.0,0.0,0.0);

    std::vector<Matrix3d> eff_curOrt;
    std::vector<Vector3d> eff_curPos;
    std::vector<Vector3d> eff_vel_cmd;

    std::vector<Vector3d> bk_curPos;
    std::vector<Vector3d> bk_vel_cmd;

    VectorXd end_Eff_refVel;
    unsigned int nOrt;
    std::cout<<"optimal contact received: "<<_opt_con_recev<<std::endl;
    if(_opt_con_recev)
    {
      std::cout<<"edp optimal data !!!"<<std::endl;
      opt_con_struct[0].xPos = _opt_Xpos;
      opt_con_struct[0].attack_ang1 = _opt_attack_angles(0);
      opt_con_struct[0].attack_ang2 = _opt_attack_angles(1);
      //opt_con_struct[0].attack_ang1 = 1.0472;
      //opt_con_struct[0].attack_ang2 = 1.5708-1.0472;
      opt_con_struct[0].con_param_received = _opt_con_recev;
    }
    
    for(unsigned int i=0;i<n_endEff;i++)
    {
        edp_dat[i].primary_ref = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,edp_dat[i].primary_refID,eff_loc_Pos,true);
        _Ort_seq<<1,1,1;
        for(unsigned int j=0; j<edp_dat[i].mv_body.size(); j++)
        {
            eff_curOrt.push_back(CalcBodyWorldOrientation(robMod_edp,Qe_ref,edp_dat[i].mv_body[0],true).transpose());
            eff_curPos.push_back(CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,edp_dat[i].mv_body[j],eff_loc_Pos,true));
        }

        nOrt = edp_dat[i].Ort_ind_ctrl.size();
        waist_curPos = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,robMod_edp.GetBodyId("Waist"),eff_loc_Pos,true);
        endEff_desPos(waist_curPos,eff_curPos,i,_cg_pos,_cg_acc,edp_dat[i].pos_ref,eff_vel_cmd);
        _edp_fb_angle = edp_fb_angle;
        if(end_Eff_refVel.size()==0)
            end_Eff_refVel = VectorXd::Zero((3+nOrt+(nCtrl_body-1)*3)*n_endEff);
        for(unsigned int k=0;k<nCtrl_body;k++)
        {
            end_Eff_refVel.segment(i*(3+nOrt)+nOrt+(k*3),3) = eff_vel_cmd[k];
        }
        eff_curOrt.clear();
        eff_curPos.clear();
        eff_vel_cmd.clear();
    }

    if(edp_dat[0].fall_dir==2)
    {
        for(unsigned int k=0; k<edp_dat[0].mvback_ID.size(); k++)
        {
            bk_curPos.push_back(CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,edp_dat[0].mvback_ID[k],eff_loc_Pos,true));
        }
        backPts_desPos(waist_curPos,bk_curPos,edp_dat[0].bkpos_ref,bk_vel_cmd);
        bk_curPos.clear();
        bk_vel_cmd.clear();
    }

    std::cout<<"Traj Count: "<<edp_dat[0].traj_count % 500<<std::endl;

    /*if(edp_dat[0].traj_count%500==0)
    {
        std::cout<<"mod check: "<<edp_dat[0].traj_count%500<<std::endl;
        eff_posref_set = false;
    }
     else
    {
        eff_posref_set = true;
    }*/
    _eff_posref_set = eff_posref_set;

    //std::cout<<"end effector ref velocity: "<<std::endl;
    //std::cout<<end_Eff_refVel.transpose()<<std::endl;

    gen_func.end_block("update control structure");
}

void Energy_Dist_PolyH::proj_cPts(const unsigned int &_effID, const Vector3d &_hpos_ref, Vector3d &_normV,
                                  double &_angle)
{
    Vector3d _p1(0.0,0.0,0.0), _p2(0.0,0.0,0.0), _p3(0.0,0.0,0.0), _p4(0.0,0.0,0.0);
    Vector3d _loc_pos(0.0,0.0,0.0), _p3_loc_pos(0.0,0.2,0.0), _p4_loc_pos(0.0,0.0,0.0), ini_pos(0.0,0.0,0.0);
    Vector3d v1(0.0,0.0,0.0), v2(0.0,0.0,0.0), vn(0.0,0.0,0.0);
    double rot_dir = 1.0;
    unsigned int minInd;
    if(edp_dat[0].polyg_Axis=="X")
        rot_dir = edp_dat[0].norm_cmp(1);
    std::string lnk_name = " ";
    lnk_name = robMod_edp.GetBodyName(edp_dat[_effID].mv_body[0]);

    edp_dat[0].fall_ang.array().abs().minCoeff(&minInd);
    std::cout<<"fall direction: "<<minInd<<std::endl;
    if(minInd==0)
    {
        if(lnk_name=="LSoftHand")
        {
            _p2 = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,robMod_edp.GetBodyId("LShr"),_loc_pos,true);
            _p3_loc_pos = edp_dat[0].normV*0.2*rot_dir;       // 0.0,0.2,0.0
            //_p3_loc_pos = gen_func.Get_rotMat(-0.78504,"Z")*_p3_loc_pos;
            //std::cout<<"_p3_loc_pos: "<<_p3_loc_pos.transpose()<<std::endl;
            _p3 = _hpos_ref + _p3_loc_pos;
            //_p3 = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,edp_dat[0].mv_body[0],_p3_loc_pos,true);
            _p4_loc_pos << 0.0,0.0,0.2;       // 0.0,0.0,0.2
            _p4 = _hpos_ref + _p4_loc_pos;
            //_p4 = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,edp_dat[0].mv_body[0],_p4_loc_pos,true);
        }
        else if(lnk_name=="RSoftHand")
        {
            _p2 = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,robMod_edp.GetBodyId("RShr"),_loc_pos,true);
            _p3_loc_pos << -1*edp_dat[0].normV*0.2*rot_dir;       // 0.0,-0.2,0.0
            _p3 = _hpos_ref + _p3_loc_pos;
            _p4_loc_pos << 0.0,0.0,0.2;       // 0.0,0.0,0.2
            _p4 = _hpos_ref + _p4_loc_pos;
        }
    }
    else
    {
        if(lnk_name=="LSoftHand")
        {
            _p2 = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,robMod_edp.GetBodyId("LShr"),_loc_pos,true);
            _p3_loc_pos = edp_dat[0].norm_cmp*0.2;       // 0.0,0.2,0.0
            _p3 = _hpos_ref + _p3_loc_pos;
            //_p3 = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,edp_dat[0].mv_body[0],_p3_loc_pos,true);
            _p4_loc_pos << 0.0,0.0,0.2;       // 0.0,0.0,0.2
            _p4 = _hpos_ref + _p4_loc_pos;
            //_p4 = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,edp_dat[0].mv_body[0],_p4_loc_pos,true);
        }
        else if(lnk_name=="RSoftHand")
        {
            _p2 = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,robMod_edp.GetBodyId("RShr"),_loc_pos,true);
            _p3_loc_pos << edp_dat[0].norm_cmp*0.2;       // 0.0,-0.2,0.0
            _p3 = _hpos_ref + _p3_loc_pos;
            _p4_loc_pos << 0.0,0.0,0.2;       // 0.0,0.0,0.2
            _p4 = _hpos_ref + _p4_loc_pos;
        }
    }

    _p1 = _hpos_ref;
    std::cout<<"_p3: "<<_p3.transpose()<<std::endl;
    Vector4d plane_coeff;
    plane_coeff.setZero(4);
    robot_edp->construct_plane(_p1,_p2,_p3,plane_coeff);

    Vector3d normV(0.0,0.0,0.0);
    normV = plane_coeff.segment(0,3);
    normV = normV/normV.norm();
    _normV = normV;
    //std::cout<<"plane norm: "<<_normV.transpose()<<std::endl;
    v1 = _p4-_p1;
    v2 = _p2-_p1;
    vn = v1.cross(v2);
    robot_edp->Planar_angle(v1,v2,vn,1,_angle);
    std::cout<<"Planar_angle: "<<_angle<<std::endl;

}

void Energy_Dist_PolyH::control_endEff(const double &_step_time, const double &_current_time, VectorXd &_qd_endEff, MatrixXd &_Nedp, VectorXd &_cart_err, Vector2d &_cur_att_ang, VectorXd &_hand_pos, VectorXd &_hand_ort)
{
    gen_func.start_block("END EFFECTOR CONTROL");
    unsigned int n_endEff = edp_dat[0].n_endEff;
    //std::cout<<"Activate end-effector control: "<<act_effctrl<<std::endl;
    unsigned int nOrt = edp_dat[0].Ort_ind_ctrl.size();
    unsigned int nCtlr_bod = edp_dat[0].mv_body.size()-1;
    unsigned int sInd = 0;
    MatrixXd J_eff, pi_J_eff, tempJ, tempJ_B;
    Matrix3d tempM3, eff_Ort_cur;
    Vector3d body_loc_pos(0.0,0.0,0.0), eff_ort_err, eff_pos_cur;
    Vector3d tempKp(1.0,1.0,1.0);
    VectorXd eff_pose_err, eff_vel_cur, eff_vel_ref, eff_vel_err, tempP, tempV, waist_vel;
    double current_time = _step_time*edp_dat[0].traj_count;
    VectorXd tempK,tempD,tempKeff;
    tempK = VectorXd::Ones((3+nOrt+(nCtlr_bod*3))*n_endEff);
    tempD = tempK;
    tempKeff = tempK;
    tempK = tempK*edp_dat[0].Kp;//((-1.25*current_time)/(-1.25-current_time+1)));
    tempK.segment(0,3) = tempKp*edp_dat[0].Kp*0.75;
    //tempK.segment(3,3) = tempKp*edp_dat[0].Kp*2;
    tempK(5) = tempKp(1)*edp_dat[0].Kp*2.5;
    tempK(4) = tempKp(1)*edp_dat[0].Kp*5;
    tempK(3) = tempKp(1)*edp_dat[0].Kp*2.5;
    //tempK.segment(6,3) = tempKp*edp_dat[0].Kp*1.5;
    //tempK.segment(9,3) = tempKp*edp_dat[0].Kp*1.25;
    //tempK(8) = tempKp(1)*edp_dat[0].Kp*2;
    tempK(11) = tempKp(1)*edp_dat[0].Kp*2.5;
    tempK(9) = tempKp(1)*edp_dat[0].Kp*2.5;
    //tempK.segment(3,3) = tempKp*edp_dat[0].Kp*1.5;
    //tempK.segment(9,3) = tempKp*edp_dat[0].Kp*1.5;
    MatrixXd Kgain;
    Kgain = tempK.asDiagonal();
    tempD = tempD*edp_dat[0].Kd;//((-1.25*current_time)/(-1.25-current_time+1)));
    tempD.segment(0,3) = tempKp*edp_dat[0].Kd*0.5;
    //tempD.segment(6,3) = tempKp*edp_dat[0].Kd*1.0;
    //tempD.segment(9,3) = tempKp*edp_dat[0].Kd*1.0;
    //tempD.segment(3,2) = tempKp.head(2)*edp_dat[0].Kd*1.75;
    //tempD(8) = tempKp(1)*edp_dat[0].Kd*1.25;
    //tempD(11) = tempKp(1)*edp_dat[0].Kd*1.25;
    //tempD(5) = tempKp(1)*edp_dat[0].Kd*0.0;
    //tempD.segment(3,3) = tempKp*edp_dat[0].Kd*1.25;
    MatrixXd Dgain;
    Dgain = tempD.asDiagonal();
    std::vector<Vector3d> int_pos, int_vel;
    
    edp_dat[0].interp_time = edp_dat[0].interp_time + _step_time;
    current_time = edp_dat[0].interp_time;
    // Initialization of the variables
    J_eff = MatrixXd::Zero((3+nOrt+(nCtlr_bod*3))*n_endEff,robMod_edp.dof_count);
    //_Jeff = MatrixXd::Zero((3+nOrt)*n_endEff,robMod_edp.dof_count);
    pi_J_eff = MatrixXd::Zero(robMod_edp.dof_count,(3+nOrt+(nCtlr_bod*3))*n_endEff);
    //_pi_Jeff = MatrixXd::Zero(robMod_edp.dof_count,(3+nOrt)*n_endEff);
    eff_ort_err = VectorXd::Zero(3);
    eff_vel_ref = VectorXd::Zero((3+nOrt+(nCtlr_bod*3))*n_endEff);
    eff_pose_err = VectorXd::Zero((3+nOrt+(nCtlr_bod*3))*n_endEff);
    eff_vel_err = VectorXd::Zero((3+nOrt+(nCtlr_bod*3))*n_endEff);
    eff_vel_cur = VectorXd::Zero(6);
    Vector3d ang_vel(0.0,0.0,0.0);
    tempV =VectorXd::Zero(6);
    _cart_err = VectorXd::Zero(12);
    for(unsigned int j=0;j<n_endEff;j++)
    {
        for(unsigned int k=0; k<nCtlr_bod+1;k++)
        {
            std::cout<<"End Effector body: "<<robMod_edp.GetBodyName(edp_dat[j].mv_body[k])<<std::endl;
            eff_pos_cur = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,edp_dat[j].mv_body[k],
                                                    body_loc_pos,true);
            eff_vel_cur = CalcPointVelocity6D(robMod_edp,Qe_ref,Qde_ref,edp_dat[j].mv_body[k],
                                              body_loc_pos,true);
	    //waist_vel = CalcPointVelocity(robMod_edp,Qe_ref,Qde_ref,robMod_edp.GetBodyId("Waist"),body_loc_pos,true);
	    //eff_vel_cur.tail(3) = eff_vel_cur.tail(3) - waist_vel; 
	    //std::cout<<"current velocity: "<<eff_vel_cur.transpose()<<std::endl;
	    //std::cout<<"relative velocity: "<<(eff_vel_cur.tail(3)-waist_vel).transpose()<<std::endl;
            if(k==0)
            {
            eff_Ort_cur = CalcBodyWorldOrientation(robMod_edp,Qe_ref,edp_dat[j].mv_body[k],true).transpose();
            Vector3d eul_ortH(0.0,0.0,0.0);
	    robot_edp->Get_RPY(eff_Ort_cur,eul_ortH);
	    _hand_ort.tail(3) = eul_ortH;	    
	    Vector4d ini_Quat(0.0,0.0,0.0,0.0);
	    robot_edp->Get_Quat(eff_Ort_cur,ini_Quat);
	    std::cout<<"ini Rot: "<<eff_Ort_cur<<std::endl;
	   
            /*std::cout<<"Current Orientation: "<<std::endl;
            std::cout<<eff_Ort_cur<<std::endl;
            std::cout<<"Desired Orientation: "<<std::endl;
            std::cout<<edp_dat[j].des_Ort[k]<<std::endl;*/
	    
	    if(edp_dat[0].traj_count<=1)
	    {	      
	      edist_ort_traj_gen(eff_Ort_cur,edp_dat[j].des_Ort[k],current_time);
	    }
	    edist_cart_traj_gen(edp_dat[j].pos_ref[k],eff_pos_cur,current_time);	   	    
	    Matrix3d _int_Ort;
	    _int_Ort = Matrix3d::Identity();
	    edist_traj_int(current_time,int_pos,int_vel,_int_Ort);
	    robot_edp->Get_RPY(_int_Ort,eul_ortH);
	    _hand_ort.head(3) = eul_ortH; 
	    Vector4d inst_Quat(0.0,0.0,0.0,0.0);
	    robot_edp->Get_Quat(_int_Ort,inst_Quat);	    
	    robot_edp->Get_Quat_AngVel(int_Quat_dt,inst_Quat,_step_time,ang_vel);
	     std::cout<<"int Quat_dt: "<<int_Quat_dt.transpose()<<std::endl;
	    int_Quat_dt = inst_Quat;
	    std::cout<<"inst Quat: "<<inst_Quat.transpose()<<std::endl;
            //eff_ort_err = 1.5*0.5*((eff_Ort_cur.col(0).cross(edp_dat[j].des_Ort[k].col(0))) + (eff_Ort_cur.col(1).cross(edp_dat[j].des_Ort[k].col(1))) +
            //                       (eff_Ort_cur.col(2).cross(edp_dat[j].des_Ort[k].col(2))));
	    eff_ort_err = 1.0*0.5*((eff_Ort_cur.col(0).cross(_int_Ort.col(0))) + (eff_Ort_cur.col(1).cross(_int_Ort.col(1))) +
                                  (eff_Ort_cur.col(2).cross(_int_Ort.col(2))));
	    
            }
            std::cout<<"Current Position: "<<std::endl;
            std::cout<<eff_pos_cur.transpose()<<std::endl;
            std::cout<<"Interpolated Position: "<<std::endl;
            std::cout<<int_pos[k].transpose()<<std::endl;
            
            tempJ = MatrixXd::Zero(6,robMod_edp.dof_count);
            CalcPointJacobian6D(robMod_edp,Qe_ref,edp_dat[j].mv_body[k],body_loc_pos,tempJ,true);
           
            if(k==0)
            {
                if(nOrt==3)
                {
                    tempP = VectorXd::Zero(6);
                    tempP.head(3) = eff_ort_err;
                    //tempP.tail(3) = edp_dat[j].pos_ref[k] - eff_pos_cur;
		    tempP.tail(3) = int_pos[k]-eff_pos_cur;
                    //_hand_pos.head(3) = edp_dat[j].pos_ref[k];
		    _hand_pos.head(3) = int_pos[k];
		    _hand_pos.tail(3) = eff_pos_cur;
                    tempV =VectorXd::Zero(6);
                    tempV = eff_vel_cur;
		    tempV.tail(3) = int_vel[k]-tempV.tail(3);
		    //tempV.tail(3) = -1*tempV.tail(3);
		    tempV.head(3) = ang_vel-tempV.head(3);		    

                    J_eff.block(j*(3+nOrt+(nCtlr_bod*3)),0,(3+nOrt),robMod_edp.dof_count) = tempJ;
                }
                else
                {
                    tempP = VectorXd::Zero(3+nOrt);
                    tempV = VectorXd::Zero(3+nOrt);
                    for(unsigned int l=0;l<nOrt;l++)
                    {
                        tempP(l) = eff_ort_err(edp_dat[j].Ort_ind_ctrl[l]);
                        tempV(l) = eff_vel_cur(edp_dat[j].Ort_ind_ctrl[l]);
                        J_eff.row(l+(j*(3+nOrt+(nCtlr_bod*3)))) = tempJ.row(edp_dat[j].Ort_ind_ctrl[l]);
                    }
                    Vector3d tempV2(0.0,0.0,0.0);
                    tempV2 = edp_dat[j].pos_ref[k] - eff_pos_cur;
                    tempP.tail(3) = tempV2;
                    tempV.tail(3) = eff_vel_cur.tail(3);
                    J_eff.block(nOrt+(j*(3+nOrt+(nCtlr_bod*3))),0,3,robMod_edp.dof_count) = tempJ.block(3,0,3,robMod_edp.dof_count);
                }
                eff_pose_err.segment(j*(3+nOrt+(nCtlr_bod*3)),3+nOrt) = tempP;
                //eff_vel_err.segment(j*(3+nOrt+(nCtlr_bod)*3),3+nOrt) = eff_vel_ref.segment(j*(3+nOrt+(nCtlr_bod*3)),3+nOrt) - tempV;
		eff_vel_err.segment(j*(3+nOrt+(nCtlr_bod)*3),3+nOrt) = tempV;
            }
            else
            {
                tempP = VectorXd::Zero(3);
                //tempP = edp_dat[j].pos_ref[k] - eff_pos_cur;
		tempP = int_pos[k] - eff_pos_cur;
                
                tempV =VectorXd::Zero(3);
                tempV = eff_vel_cur.tail(3);
		tempV = int_vel[k]-eff_vel_cur.tail(3);		
                sInd = j*(3+nOrt+(nCtlr_bod*3))+(3+nOrt)+((k-1)*3);
                J_eff.block(sInd,0,3,robMod_edp.dof_count) = tempJ.block(3,0,3,robMod_edp.dof_count);

                eff_pose_err.segment(sInd,3) = tempP;
                //eff_vel_err.segment(sInd,3) = eff_vel_ref.segment(sInd,3) - tempV;
		eff_vel_err.segment(sInd,3) = tempV;		
		//_cart_err.segment(sInd,3) = eff_pos_cur;
		
		//Attack angle error
		Vector3d v1(1.0,0.0,0.0), v2(0.0,0.0,0.0), v3(0.0,0.0,0.0);
		v2 = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,edp_dat[j].mv_body[k-1],
                                                    body_loc_pos,true);
		v1 = v2 + v1;
		v3 = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,edp_dat[j].mv_body[k],
                                                    body_loc_pos,true);
		robot_edp->Planar_angle(v1-v2,v3-v2,(v1-v2).cross(v3-v2),1,_cur_att_ang(k-1));
            }
        }
    }
    int_pos.clear();
    int_vel.clear();
    //pi_J_eff = robot_edp->Get_pseudoInverse(J_eff);
    //eff_pose_desVel << 0.05,0.05,0.1,0.1,0.1,0.05,0.05,0.1,0.1,0.1;
    
    _cart_err = eff_pose_err;
    std::cout<<"eff pose error: "<<eff_pose_err.transpose()<<std::endl;
    std::cout<<"eff vel error: "<<eff_vel_err.transpose()<<std::endl;
    std::cout<<"current attack angles: "<<_cur_att_ang.transpose()<<std::endl;
    //std::cout<<"JAcobian size: "<<J_eff.rows()<<" x "<<J_eff.cols()<<std::endl;
    //std::cout<<"gain vector: "<<tempK.transpose()<<std::endl;
    //std::cout<<"Keff vector: "<<tempKeff.transpose()<<std::endl;

    //_qd_endEff = pi_J_eff*((Kgain*eff_pose_err) + (Dgain*eff_vel_err));
    nullspace_qd(J_eff,Kgain,Dgain,eff_pose_err,eff_vel_err,_qd_endEff);
    robot_edp->Get_Jacob_NullSpace(Qe_ref,J_eff,_Nedp);
    std::cout<<"edp qd: "<<_qd_endEff.transpose()<<std::endl;
    edp_dat[0].traj_count = edp_dat[0].traj_count + 1;
    gen_func.end_block("End Effector Control");
}

void Energy_Dist_PolyH::control_backPts(const double &_step_time, const double &_current_time,
                                        VectorXd &_qd_backPts)
{
    gen_func.start_block("Back Contact Points Control");
    unsigned int n_bkPts = edp_dat[0].mvback_ID.size();
    unsigned int ctrl_dim = 1;
    Vector3d body_loc_pos(0.0,0.0,0.0), bk_pos_cur(0.0,0.0,0.0), bk_vel_cur(0.0,0.0,0.0);
    VectorXd bk_pos_err, bk_vel_err, bk_vel_ref, tempK, tempD, tempKeff, endEff_qdref;
    MatrixXd J_back, pi_J_back, tempJ;
    double current_time = _step_time*edp_dat[0].traj_count;

    // K and D gain matrices
    tempK = VectorXd::Ones(n_bkPts*ctrl_dim);
    tempD = tempK;
    tempKeff = tempK;
    tempK = tempK*(edp_dat[0].Kp*((-1.2*_current_time)/(-1.2-_current_time+1)));
    MatrixXd Kgain;
    Kgain = tempK.asDiagonal();
    tempD = tempD*(edp_dat[0].Kd*((-1.2*_current_time)/(-1.2-_current_time+1)));
    MatrixXd Dgain, Ns;
    Dgain = tempD.asDiagonal();

    // Initialization of the variables
    J_back = MatrixXd::Zero(ctrl_dim*n_bkPts,robMod_edp.dof_count);
    endEff_qdref = VectorXd::Zero(robMod_edp.dof_count);
    pi_J_back = MatrixXd:: Zero(robMod_edp.dof_count,ctrl_dim);
    bk_vel_ref = VectorXd::Zero(ctrl_dim*n_bkPts);
    bk_pos_err = VectorXd::Zero(ctrl_dim*n_bkPts);
    bk_vel_err = VectorXd::Zero(ctrl_dim*n_bkPts);

    endEff_qdref = _qd_backPts;   //  storing end-effector qd values
    for(unsigned int j=0; j<n_bkPts; j++)
    {
        bk_pos_cur = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,edp_dat[0].mvback_ID[j],body_loc_pos,true);
        bk_vel_cur = CalcPointVelocity(robMod_edp,Qe_ref,Qde_ref,edp_dat[0].mvback_ID[j],body_loc_pos,true);

        std::cout<<"Current Position: "<<std::endl;
        std::cout<<bk_pos_cur.transpose()<<std::endl;
        std::cout<<"Desired Position: "<<std::endl;
        std::cout<<edp_dat[0].bkpos_ref[j].transpose()<<std::endl;

        tempJ = MatrixXd::Zero(3,robMod_edp.dof_count);
        CalcPointJacobian(robMod_edp,Qe_ref,edp_dat[0].mvback_ID[j],body_loc_pos,tempJ,true);
        J_back.block(j*ctrl_dim,0,ctrl_dim,robMod_edp.dof_count) = tempJ.block(0,0,ctrl_dim,robMod_edp.dof_count);
        bk_pos_err.segment(j*ctrl_dim,ctrl_dim) = edp_dat[0].bkpos_ref[j].head(ctrl_dim)-bk_pos_cur.head(ctrl_dim);
        bk_vel_err.segment(j*ctrl_dim,ctrl_dim) = bk_vel_err.segment(j*ctrl_dim,ctrl_dim) - bk_vel_cur.head(ctrl_dim);
    }
    //std::cout<<"back points Jacobian: "<<J_back<<std::endl;
    //std::cout<<"bk_pos_err: "<<bk_pos_err.transpose()<<std::endl;
    _qd_backPts = robot_edp->Get_pseudoInverse(J_back)*((Kgain*bk_pos_err) + (Dgain*bk_vel_err));
    robot_edp->Get_Jacob_NullSpace(Qe_ref,J_back,Ns);
    _qd_backPts = _qd_backPts + (Ns*endEff_qdref);
    std::cout<<"back control qd: "<<_qd_backPts.transpose()<<std::endl;
    gen_func.end_block("Back Contact Points Control");
}


/*void Energy_Dist_PolyH::nullspace_qd(const MatrixXd &_Jeff, const MatrixXd &_Kgain, const MatrixXd &_Dgain,
                                     const VectorXd &_pos_err, const VectorXd &_vel_err,
                                     VectorXd &_qd)
{
    unsigned int n_endEff = edp_dat[0].n_endEff;
    unsigned int nOrt = edp_dat[0].Ort_ind_ctrl.size();
    unsigned int nCtlr_bod = edp_dat[0].mv_body.size();

    MatrixXd tempJ6 = MatrixXd::Zero(6,robMod_edp.dof_count);
    MatrixXd tempJ3 = MatrixXd::Zero(3,robMod_edp.dof_count);
    MatrixXd Ns;
    VectorXd temp_qd = VectorXd::Zero(robMod_edp.dof_count);
        for(unsigned int k=0; k<nCtlr_bod; k++)
        {
         if(k==0)
         {
             tempJ6 = _Jeff.block(k*6,0,6,robMod_edp.dof_count);
             _qd = robot_edp->Get_pseudoInverse(tempJ6)*(_Kgain.block(0,0,6,6)*_pos_err.segment(k,6) + _Dgain.block(0,0,6,6)*_vel_err.segment(k,6));
             std::cout<<"qd (hand): "<<_qd.transpose()<<std::endl;
         }
         else
         {
             tempJ3 = _Jeff.block(6+(k-1)*3,0,3,robMod_edp.dof_count);
             temp_qd = robot_edp->Get_pseudoInverse(tempJ3)*(_Kgain.block(6+(k-1)*3,6+(k-1)*3,3,3)*_pos_err.segment(6+(k-1)*3,3) + _Dgain.block(6+(k-1)*3,6+(k-1)*3,3,3)*_vel_err.segment(6+(k-1)*3,3));
             std::cout<<"temp_qd: "<<temp_qd.transpose()<<std::endl;

             //robot_edp->Get_Jacob_NullSpace(Qe_ref,tempJ6,Ns);
             //std::cout<<"Ns*temp_qd: "<<(Ns*temp_qd).transpose()<<std::endl;
             _qd = _qd + temp_qd;
         }
        }
    std::cout<<"projected qd vector: "<<_qd.transpose()<<std::endl;
}*/

void Energy_Dist_PolyH::nullspace_qd(const MatrixXd &_Jeff, const MatrixXd &_Kgain, const MatrixXd &_Dgain,
                                     const VectorXd &_pos_err, const VectorXd &_vel_err,
                                     VectorXd &_qd)
{
    unsigned int n_endEff = edp_dat[0].n_endEff;
    unsigned int nOrt = edp_dat[0].Ort_ind_ctrl.size();
    unsigned int nCtlr_bod = edp_dat[0].mv_body.size();

    MatrixXd tempJ6 = MatrixXd::Zero(6,robMod_edp.dof_count);
    MatrixXd tempJ3 = MatrixXd::Zero(3,robMod_edp.dof_count);
    MatrixXd Ns;
    VectorXd temp_qd1 = VectorXd::Zero(robMod_edp.dof_count);
    VectorXd temp_qd2 = VectorXd::Zero(robMod_edp.dof_count);
    _qd = VectorXd::Zero(robMod_edp.dof_count);
    unsigned int tot_ind_eff, sInd;
    tot_ind_eff = nOrt + (nCtlr_bod*3);
    sInd = 0;
    for(unsigned int j=0; j<n_endEff; j++)
    {
        sInd = j*tot_ind_eff;
        for(unsigned int k=0; k<nCtlr_bod; k++)
        {
            if(k==0)
            {
                tempJ6 = _Jeff.block(sInd+(k*6),0,6,robMod_edp.dof_count);
                temp_qd1 = robot_edp->Get_pseudoInverse(tempJ6)*(_Kgain.block(0,0,6,6)*_pos_err.segment(sInd+k,6) + _Dgain.block(0,0,6,6)*_vel_err.segment(sInd+k,6));
                //std::cout<<"qd (hand): "<<temp_qd1.transpose()<<std::endl;
            }
            else
            {
                //if(k==1)
                //{
                    tempJ3 = _Jeff.block((sInd+6)+(k-1)*3,0,3,robMod_edp.dof_count);
                    temp_qd2 = robot_edp->Get_pseudoInverse(tempJ3)*(_Kgain.block(6+(k-1)*3,6+(k-1)*3,3,3)*_pos_err.segment((sInd+6)+(k-1)*3,3) + _Dgain.block(6+(k-1)*3,6+(k-1)*3,3,3)*_vel_err.segment((sInd+6)+(k-1)*3,3));
                    //std::cout<<"temp_qd: "<<temp_qd2.transpose()<<std::endl;
                //}
                /*else
                {
                    tempJ3 = _Jeff.block((sInd+6)+(k-1)*3+1,0,1,robMod_edp.dof_count);
                    temp_qd2 = robot_edp->Get_pseudoInverse(tempJ3)*(_Kgain.block(6+(k-1)*3+1,6+(k-1)*3+1,1,1)*_pos_err.segment((sInd+6)+(k-1)*3+1,1) + _Dgain.block(6+(k-1)*3+1,6+(k-1)*3+1,1,1)*_vel_err.segment((sInd+6)+(k-1)*3+1,1));
                    //std::cout<<"temp_qd: "<<temp_qd2.transpose()<<std::endl;
                }*/

                
                //robot_edp->Get_Jacob_NullSpace(Qe_ref,tempJ6,Ns);
		//std::cout<<"Ns: "<<Ns<<std::endl;
                //std::cout<<"Ns*temp_qd: "<<(Ns*temp_qd2).transpose()<<std::endl;
                temp_qd1 = temp_qd1 + temp_qd2;
            }
            tempJ3 = MatrixXd::Zero(3,robMod_edp.dof_count);
            //tempJ6 = MatrixXd::Zero(6,robMod_edp.dof_count);
        }
        if(j==1)
        {
            MatrixXd tempJ = MatrixXd::Zero(tot_ind_eff,robMod_edp.dof_count);
            tempJ = _Jeff.block(0,0,tot_ind_eff,robMod_edp.dof_count);
            robot_edp->Get_Jacob_NullSpace(Qe_ref,tempJ,Ns);
            _qd = _qd + (Ns*temp_qd1);
        }
        else
        {
            _qd = _qd + temp_qd1;
        }
        //std::cout<<"End Effector "<<j<<" qd: "<<_qd.transpose()<<std::endl;
    }
    //std::cout<<"projected qd vector: "<<_qd.transpose()<<std::endl;
}


void Energy_Dist_PolyH::endEff_desPos(const Vector3d &waist_cur, const std::vector<Vector3d> &endEff_cur, const unsigned int &eff_ID,
                                      const Vector3d &_cg_pos, const Vector3d &_cg_acc,
                                      std::vector<Vector3d> &endEff_tgt, std::vector<Vector3d> &vel_cmd)
{
    gen_func.start_block("desired end-effector pose");
    endEff_tgt.clear();
    vel_cmd.clear();


    Vector3d rel_effpos(0.0,0.0,0.0), rel_effvel(0.0,0.0,0.0), CoG_vel(0.0,0.0,0.0), loc_pos(0.0,0.0,0.0);
    Vector3d base_ref(0.0,0.0,0.0), prime_ref(0.0,0.0,0.0), normV(0.0,0.0,0.0);
    Matrix3d temp_Ort;
    double angle = 0;
    temp_Ort = Matrix3d::Identity();

    Vector3d effPos_max(0.0,0.0,0.0);
    //pt_waist = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,robMod_edp.GetBodyId("Waist"),loc_pos,true);
    robot_edp->Get_COG_Velocity(Qe_ref,Qde_ref,CoG_vel);
    base_ref = waist_cur;
    prime_ref = edp_dat[eff_ID].primary_ref;
    std::cout<<"eff_posref_set: "<<eff_posref_set<<std::endl;
    if(endEff_cur[0](2)<=0.05)
        edp_dat[0].freeze_posref = true;
    if(!eff_posref_set)
    {
        if(edp_dat[eff_ID].eff_MaxPos.size()>=endEff_cur.size())
        edp_dat[eff_ID].eff_MaxPos.clear();
        for(unsigned int j=0; j<endEff_cur.size(); j++)
        {
            if(j==0)
            {
                if(edp_dat[0].fall_dir==0)
                   endEff_PosRefX(eff_ID,base_ref,prime_ref,_cg_pos,_cg_acc,edp_dat[eff_ID].h_crad[j],
                              edp_dat[eff_ID].mv_body[j],edp_dat[eff_ID].plane_ref(j), rel_effpos);
                else if(edp_dat[0].fall_dir==2)
                   endEff_PosRefB(eff_ID,base_ref,prime_ref,edp_dat[eff_ID].h_crad[j],
                                  edp_dat[eff_ID].mv_body[j],edp_dat[eff_ID].plane_ref(j),rel_effpos);		  
                else if((edp_dat[0].fall_dir==1)||(edp_dat[0].fall_dir==3))
                   endEff_PosRefY(base_ref, prime_ref, edp_dat[eff_ID].h_crad[j],
                               edp_dat[eff_ID].mv_body[j],edp_dat[eff_ID].plane_ref(j), rel_effpos);
                else
                   std::cout<<"No valid fall direction: "<<edp_dat[0].fall_dir<<std::endl;
                proj_cPts(eff_ID,rel_effpos,normV,angle);
                edp_dat[eff_ID].eff_MaxPos.push_back(rel_effpos);
		
		edp_fb_angle = 0.26;
            }
            else
            {
	      if(!opt_con_struct[0].con_param_received)
	      {
                if(j==1)
                  angle = 1.0472;  //1.0472
                else
                  angle = 2.0944; // 2.0944
	      }
	      else
	      {
		if(j==1)
                  angle = opt_con_struct[0].attack_ang1;  //1.0472
                else
                  angle = 1.5708 + ((1.5708-opt_con_struct[0].attack_ang1)); // 2.0944
	      }
                //endEff_Fpolyg(eff_ID,j,normV,angle,prime_ref,rel_effpos);       
		endEff_Fpolyg2(eff_ID,j,normV,angle,prime_ref,rel_effpos); 
                edp_dat[eff_ID].eff_MaxPos.push_back(rel_effpos);
            }
            prime_ref = rel_effpos;
        }       
         std::cout<<"optimal contact angle1: "<<opt_con_struct[0].attack_ang1<<std::endl;
         // Rotate plane contact
         /*if(eff_ID==0)
	 {
           if(robMod_edp.GetBodyName(edp_dat[0].mv_body[0])=="LSoftHand")
               rot_planeCon(-1*edp_dat[0].rot_plane_ang(edp_dat[0].fall_dir),base_ref,"Z");
           else if(robMod_edp.GetBodyName(edp_dat[0].mv_body[0])=="RSoftHand")
               rot_planeCon(edp_dat[0].rot_plane_ang(edp_dat[0].fall_dir),base_ref,"Z");
           else
               std::cout<<"No valid end effector selected !!!"<<std::endl;
	 }*/
	 
	 //Rotate Upper Body Polygon
	 rot_UBody_polyg(base_ref);

        //if((std::abs(Qe_ref(3))>=0.9)||(std::abs(Qe_ref(4))>=0.9))
        if(endEff_cur[0](2)<=0.15)
        {
            eff_posref_set = true;
            update_stop_ort(0) = Qe_ref(3);
            update_stop_ort(1) = Qe_ref(4);
            update_stop_ort(2) = Qe_ref(5);
        }
    }

    Vector3d rot_effPos_max(0.0,0.0,0.0), RPY(0.0,0.0,0.0);
    RPY<<Qe_ref(3)-update_stop_ort(0),Qe_ref(4)-update_stop_ort(1),Qe_ref(5)-update_stop_ort(2);
    Base_Ort_Mat = robot_edp->Get_des_Orientation(temp_Ort,RPY);

    std::cout<<"waist cur: "<<waist_cur.transpose()<<std::endl;
    std::string temp_string = " ";
    for(unsigned int j=0; j<endEff_cur.size();j++)
    {
        effPos_max = edp_dat[eff_ID].eff_MaxPos[j];
        std::cout<<"effector position max: "<<effPos_max.transpose()<<std::endl;

        if(eff_posref_set)
        {
            //rot_effPos_max = (Base_Ort_Mat*(effPos_max-waist_cur))+waist_cur;
            //effPos_max = rot_effPos_max;
            //std::cout<<"rotated effector position max: "<<effPos_max.transpose()<<std::endl;
        }

        rel_effpos = effPos_max;

        if(!edp_dat[0].freeze_posref)
        {
            endEff_tgt.push_back(rel_effpos);
            if(edp_dat[eff_ID].eff_prevPos.size()>=3)
            edp_dat[eff_ID].eff_prevPos.clear();
            edp_dat[eff_ID].eff_prevPos.push_back(endEff_cur[j]);
            std::cout<<"effector set target: "<<endEff_tgt[j].transpose()<<std::endl;
        }
        else
        {
            std::cout<<"Enters freeze pos ref !!!"<<std::endl;
            endEff_tgt.push_back(edp_dat[eff_ID].eff_prevPos[j]);
            std::cout<<"traget pos: "<<endEff_tgt[j].transpose()<<std::endl;
        }
        vel_cmd.push_back(endEff_tgt[j]-endEff_cur[j]);
    }
    gen_func.end_block("desired end-effector pose");
}

void Energy_Dist_PolyH::backPts_desPos(const Vector3d &waist_cur, const std::vector<Vector3d> &back_pts_cur,
                                       std::vector<Vector3d> &backPos_tgt, std::vector<Vector3d> &vel_cmd)
{
    gen_func.start_block("back desired position");
    backPos_tgt.clear();
    vel_cmd.clear();

    Matrix3d temp_Ort;
    temp_Ort = Matrix3d::Identity();
    Vector3d backPos_max(0.0,0.0,0.0), rel_backPos(0.0,0.0,0.0);
    std::cout<<"back points size: "<<back_pts_cur.size()<<std::endl;
    std::cout<<"back points cur pose: "<<back_pts_cur[0].transpose()<<std::endl;
    if(back_pts_cur[0](2)<0.15)
        edp_dat[0].freeze_posref = true;

    if(!eff_posref_set)
    {
        if(edp_dat[0].bpts_MaxPos.size()>=2)
            edp_dat[0].bpts_MaxPos.clear();

        backPts_PosRef(edp_dat[0].bpts_MaxPos);
        if(back_pts_cur[0](2)<=0.2)
        {
            eff_posref_set = true;
            update_stop_ort(0) = Qe_ref(3);
            update_stop_ort(1) = Qe_ref(4);
            update_stop_ort(2) = Qe_ref(5);
        }
    }

    Vector3d rot_backPos_max(0.0,0.0,0.0), RPY(0.0,0.0,0.0);
    RPY<<Qe_ref(3)-update_stop_ort(0),Qe_ref(4)-update_stop_ort(1),Qe_ref(5)-update_stop_ort(2);
    Base_Ort_Mat = robot_edp->Get_des_Orientation(temp_Ort,RPY);

    std::cout<<"waist cur: "<<waist_cur.transpose()<<std::endl;
    std::string temp_string = " ";
    for(unsigned int j=0; j<back_pts_cur.size();j++)
    {
        backPos_max = edp_dat[0].bpts_MaxPos[j];
        std::cout<<"back position max: "<<backPos_max.transpose()<<std::endl;

        if(eff_posref_set)
        {
            rot_backPos_max = (Base_Ort_Mat*(backPos_max-waist_cur))+waist_cur;
            backPos_max = rot_backPos_max;
            std::cout<<"rotated back position max: "<<backPos_max.transpose()<<std::endl;
        }

        rel_backPos = backPos_max;

        if(!edp_dat[0].freeze_posref)
        {
            backPos_tgt.push_back(rel_backPos);
            if(edp_dat[0].bpts_prevPos.size()>=2)
                edp_dat[0].bpts_prevPos.clear();
            edp_dat[0].bpts_prevPos.push_back(back_pts_cur[j]);
            std::cout<<"back position set target: "<<backPos_tgt[j].transpose()<<std::endl;
        }
        else
        {
            std::cout<<"Enters freeze pos ref !!!"<<std::endl;
            backPos_tgt.push_back(edp_dat[0].eff_prevPos[j]);
            std::cout<<"traget pos: "<<backPos_tgt[j].transpose()<<std::endl;
        }
        vel_cmd.push_back(backPos_tgt[j]-back_pts_cur[j]);
    }
    gen_func.end_block("back desired position");
}

void Energy_Dist_PolyH::backPts_PosRef(std::vector<Vector3d> &_backPos_tgt)
{
    gen_func.start_block("back reference position");
    double ang1, rot_ang, ang_thres;
    Vector3d max_pos(0.0,0.0,0.0), rel_bodyPos(0.0,0.0,0.0), loc_pos(0.0,0.0,0.0), cur_pos(0.0,0.0,0.0);
    Vector3d ptsMax_Pos(0.0,0.0,0.0), offset_Pos(0.0,0.0,1.0), normV(0.0,0.0,0.0), ref_Pos(0.0,0.0,0.0);
    VectorXd tempQ;
    tempQ = VectorXd::Zero(robMod_edp.dof_count);
    normV = edp_dat[0].normV;

    for(unsigned int b=0; b<edp_dat[0].mvback_ID.size();b++)
    {
        if(b==0)
        {
            ref_Pos = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,robMod_edp.GetBodyId("l_sole"),loc_pos,true);
            ref_Pos(0) = ref_Pos(0) + 0.5;
            ref_Pos(1) = ref_Pos(1) - 0.0;
            rel_bodyPos = ref_Pos;
            std::cout<<"body pt pos "<<b<<": "<<rel_bodyPos.transpose()<<std::endl;
            _backPos_tgt.push_back(rel_bodyPos);
        }
        else
        {
            double dist = 0.0;
            ang_thres = -0.5;
            Vector3d pt1(0.0,0.0,0.0), pt2(0.0,0.0,0.0), p12_vec(0.0,0.0,0.0), p12_vec_n(0.0,0.0,0.0);
            pt1 = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,edp_dat[0].mvback_ID[b-1],loc_pos,true);
            pt2 = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,edp_dat[0].mvback_ID[b],loc_pos,true);
            robot_edp->eucl_distance(pt1, pt2, dist);
            pt1.head(1) = rel_bodyPos.head(1);
            p12_vec = pt2-pt1;
            p12_vec_n = p12_vec/p12_vec.norm();
            ang1 = gen_func.Get_planarAngle(offset_Pos,p12_vec_n,normV,edp_dat[0].plane_ref(0));
            std::cout<<"p12_vec angle: "<<ang1<<std::endl;
            if(ang1<=ang_thres)
                rot_ang = 0.0;
            else
                rot_ang = ang_thres-ang1;
            std::cout<<"rot_ang: "<<rot_ang<<std::endl;
            rel_bodyPos = (gen_func.Get_rotMat(rot_ang,edp_dat[0].polyg_Axis.c_str()).transpose()*(p12_vec_n))*dist + pt1;
            std::cout<<"body pt pos "<<b<<": "<<rel_bodyPos.transpose()<<std::endl;
            _backPos_tgt.push_back(rel_bodyPos);
        }
    }
    gen_func.end_block("back reference position");
}

void Energy_Dist_PolyH::sel_Ort(std::vector<unsigned int> &_Ort_ctrl, Vector3i &_Ort_seq)
{
    if(_Ort_ctrl.size()>0)
        _Ort_ctrl.clear();
    for(unsigned int k=0;k<_Ort_seq.size();k++)
    {
        if(_Ort_seq(k)==1)
            _Ort_ctrl.push_back(k);
    }
}

/*void Energy_Dist_PolyH::endEff_OrtCtrl(const unsigned int &_fall_dir,std::vector<unsigned int> &_bodyID, std::vector<Matrix3d> &_Ort_ref)
{
    if(_Ort_ref.size()>0)
        _Ort_ref.clear();

    double Angle = 0.0;
    Vector3d des_normV(0.0,-0.2,0.8),des_normV2(0.0,-0.2,0.8), cur_normV(0.0,0.0,0.0), axisV(0.0,0.0,0.0);
    // des_normV(0.0,0.0,1.0),des_normV2(0.0,-0.2,0.8)
    Matrix3d des_RotX, des_RotY;
    des_RotX = Matrix3d::Identity();
    des_RotY = Matrix3d::Identity();

    unsigned int linkId;
    Vector3d curr_effPos(0.0,0.0,0.0), loc_Pos(0.0,0.0,0.0), loc_PosX, loc_PosY;
    loc_PosX = loc_Pos;
    loc_PosX(0) = loc_PosX(0) + 0.2;
    loc_PosY = loc_Pos;
    loc_PosY(1) = loc_PosY(1) + 0.2;

    if(_fall_dir==0)
        if(_bodyID[0]==robMod_edp.GetBodyId("LSoftHand"))
        des_normV2(2) = -1*des_normV2(2);
       else
        des_normV2(2) = des_normV2(2);
    else
        des_normV2(2) = des_normV2(2)*edp_dat[0].normV[0];

    for(unsigned int i=0;i<_bodyID.size();i++)
    {
        if(i==0)
        {
            linkId = _bodyID[i];
            curr_effPos = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,linkId,loc_Pos,true);
            Matrix3d curr_Rot;
            curr_Rot = CalcBodyWorldOrientation(robMod_edp,Qe_ref,linkId,true);
            std::cout<<"Current rotation: "<<std::endl;
            std::cout<<curr_Rot<<std::endl;

            // X axis alignment
            cur_normV = CalcBodyToBaseCoordinates(robMod_edp, Qe_ref, linkId, loc_PosX, true) - curr_effPos;
            std::cout << "current norm vector X: " << cur_normV / cur_normV.norm() << std::endl;
            cur_normV = cur_normV/cur_normV.norm();
            axisV = (cur_normV.cross(des_normV));
            Angle = atan2((cur_normV.cross(des_normV)).norm(), cur_normV.dot(des_normV));
            robot_edp->Axis_ang_Mat(axisV,Angle,des_RotX);

            // Y axis alignment
            cur_normV = CalcBodyToBaseCoordinates(robMod_edp, Qe_ref, linkId, loc_PosY, true) - curr_effPos;
            std::cout << "current norm vector Y: " << cur_normV / cur_normV.norm() << std::endl;
            cur_normV = cur_normV/cur_normV.norm();
            axisV = (cur_normV.cross(des_normV2));
            Angle = atan2((cur_normV.cross(des_normV2)).norm(), cur_normV.dot(des_normV2));
            robot_edp->Axis_ang_Mat(axisV,Angle,des_RotY);

            if((_fall_dir==0)||(_fall_dir==1)||(_fall_dir==3))
            {
                std::cout << "desired rotation mat (XY rotated)" << std::endl;
                std::cout << (curr_Rot.transpose())* des_RotX*des_RotY << std::endl;
                _Ort_ref.push_back((curr_Rot.transpose())*des_RotX*des_RotY);
            }
            else
            {
                std::cout << "desired rotation mat (X rotated)" << std::endl;
                std::cout << (curr_Rot.transpose())* des_RotX << std::endl;
                _Ort_ref.push_back((curr_Rot.transpose())*des_RotX);
            }
        }
    }
}*/

void Energy_Dist_PolyH::endEff_OrtCtrl(const unsigned int &_eff_ID, const unsigned int &_fall_dir, std::vector<unsigned int> &_bodyID,
                                       std::vector<Matrix3d> &_Ort_ref)
{
    if(_Ort_ref.size()>0)
        _Ort_ref.clear();

    Matrix3d xyz_ini, ini_Rot, xyz;
    xyz_ini = Matrix3d::Identity();
    ini_Rot = Matrix3d::Identity();
    xyz = xyz_ini*ini_Rot;


    double Angle = 0.0;
    Vector3d cur_normV(0.0,0.0,0.0), axisV(0.0,0.0,0.0);
    Vector2d time_int(0,0.05);

    Matrix3d des_RotX, des_RotY, des_Rot;
    des_RotX = Matrix3d::Identity();
    des_RotY = Matrix3d::Identity();
    des_Rot = Matrix3d::Identity();

    /*for(unsigned int i=0;i<_bodyID.size();i++)
    {
        if(i==0)
        {
            // X axis alignment
            cur_normV = xyz_ini.col(0);
            std::cout << "current norm vector X: " << (cur_normV / cur_normV.norm()).transpose() << std::endl;
            std::cout << "desired norm vector X: " << des_normV.transpose() << std::endl;
            cur_normV = cur_normV/cur_normV.norm();
            axisV = (des_normV.cross(cur_normV));
            robot_edp->Planar_angle(des_normV,cur_normV,axisV,1,Angle);
            std::cout<<"Angle(X axis): "<<Angle<<std::endl;
            robot_edp->Axis_ang_Mat(axisV,Angle,des_RotX);
            std::cout<<des_RotX<<std::endl;

            // Y axis alignment
            cur_normV = xyz_ini.col(1);
            std::cout << "current norm vector Y: " << cur_normV / cur_normV.norm() << std::endl;
            cur_normV = cur_normV/cur_normV.norm();
            axisV = (des_normV2.cross(cur_normV));
            robot_edp->Planar_angle(des_normV2,cur_normV,axisV,2,Angle);
            std::cout<<"Angle(Y axis): "<<Angle<<std::endl;
            robot_edp->Axis_ang_Mat(axisV,Angle,des_RotY);
            std::cout<<des_RotY<<std::endl;

            if((_fall_dir==0)||(_fall_dir==1)||(_fall_dir==3))
            {
                std::cout << "desired rotation mat (XY rotated)" << std::endl;
                des_Rot = des_RotY.transpose()*des_RotX.transpose()*ini_Rot;
                std::cout << des_Rot << std::endl;
                _Ort_ref.push_back(des_Rot);
                //cubic_func->quat_spline_init(robMod_edp.GetBodyName(_bodyID[0]),curr_Rot,des_Rot,time_int);
            }
            else
            {
                std::cout << "desired rotation mat (X rotated)" << std::endl;
                des_Rot = des_RotY.transpose()*des_RotX.transpose()*ini_Rot;
                std::cout <<des_Rot<< std::endl;
                _Ort_ref.push_back(des_Rot);
            }
        }
    }
    xyz = xyz_ini*des_Rot;
    std::cout<<"Rotated co-ordinate frame: "<<std::endl;
    std::cout<<xyz<<std::endl;*/
    unsigned int minInd = 0;
    edp_dat[0].fall_ang.array().abs().minCoeff(&minInd);
    double Fangle = edp_dat[0].fall_ang(minInd);
    for(unsigned int i=0;i<_bodyID.size();i++)
    {
        std::cout<<"_eff_ID: "<<_eff_ID<<std::endl;
	
        if(i==0)
        {
            // X axis alignment
            cur_normV = xyz_ini.col(0);
            std::cout << "current norm vector X: " << (cur_normV / cur_normV.norm()).transpose() << std::endl;
            std::cout << "desired norm vector X: " << edp_dat[_eff_ID].ort_NormX.transpose() << std::endl;
            cur_normV = cur_normV/cur_normV.norm();
            axisV = (edp_dat[_eff_ID].ort_NormX.cross(cur_normV));
            robot_edp->Planar_angle(edp_dat[_eff_ID].ort_NormX,cur_normV,axisV,1,Angle);
            std::cout<<"Angle(X axis): "<<Angle<<std::endl;
	    if(Angle!=0)
            robot_edp->Axis_ang_Mat(axisV,Angle,des_RotX);
	    else
	      des_RotX = Matrix3d::Identity();
            std::cout<<des_RotX<<std::endl;

            // Y axis alignment
            cur_normV = xyz_ini.col(1);
            std::cout << "current norm vector Y: " << (cur_normV / cur_normV.norm()).transpose() << std::endl;
	     std::cout << "desired norm vector Y: " << edp_dat[_eff_ID].ort_NormY.transpose() << std::endl;
	     std::cout<<"desired norm vector Y (rotated): "<<gen_func.Get_rotMat(Fangle,"Z")*(edp_dat[_eff_ID].ort_NormY) <<std::endl;
            cur_normV = cur_normV/cur_normV.norm();
            axisV = (edp_dat[_eff_ID].ort_NormY.cross(cur_normV));
            robot_edp->Planar_angle(gen_func.Get_rotMat(Fangle,"Z")*edp_dat[_eff_ID].ort_NormY,cur_normV,axisV,2,Angle);
            std::cout<<"Angle(Y axis): "<<Angle<<std::endl;
	    if(Angle!=0)
            robot_edp->Axis_ang_Mat(axisV,Angle,des_RotY);
	    else
	      des_RotY = Matrix3d::Identity();
            std::cout<<des_RotY<<std::endl;

            if((_fall_dir==0)||(_fall_dir==1)||(_fall_dir==3))
            {
                std::cout << "desired rotation mat (XY rotated)" << std::endl;
                des_Rot = des_RotY.transpose()*des_RotX.transpose()*ini_Rot;
                std::cout << des_Rot << std::endl;
                _Ort_ref.push_back(des_Rot);
                //cubic_func->quat_spline_init(robMod_edp.GetBodyName(_bodyID[0]),curr_Rot,des_Rot,time_int);
            }
            else
            {
                std::cout << "desired rotation mat (X rotated)" << std::endl;
                des_Rot = des_RotY.transpose()*des_RotX.transpose()*ini_Rot;
                std::cout <<des_Rot<< std::endl;
                _Ort_ref.push_back(des_Rot);
            }
        }
    }
    xyz = xyz_ini*des_Rot;
    std::cout<<"Rotated co-ordinate frame: "<<std::endl;
    std::cout<<xyz<<std::endl;
}

void Energy_Dist_PolyH::endEff_PosRef(const Vector3d &_base_ref, const Vector3d &_primary_Cref, const double &_sec_Crad,
                                      const unsigned int &_chain_ind, const double &_plane_ref, Vector3d &Pos_ref)
{
    gen_func.start_block("position reference");

    Vector3d pt_waist(0.0,0.0,0.0), pt_mv(0.0,0.0,0.0), loc_pos(0.0,0.0,0.0);
    double ang1, ang2, p_Crad, max_len;
    bool vel_cor = false;
    robot_edp->eucl_distance(_base_ref,_primary_Cref,p_Crad);
    if(_sec_Crad<=p_Crad)
        max_len = _sec_Crad;
    else
        max_len = p_Crad;

    pt_waist = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,robMod_edp.GetBodyId("Waist"),loc_pos,true);
    pt_mv = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,_chain_ind,loc_pos,true);
    std::cout<<"current hand pos: "<<pt_mv.transpose()<<std::endl;
    // Maximum Energy Reduction Contact
    Vector3d Bmv_vec(0.0,0.0,0.0), norm_Sh(0.0,0.0,0.0), W_pref_vec(0.0,0.0,0.0), Vel_vec(0.0,0.0,0.0), normal_Sh(0.0,0.0,0.0);
    Bmv_vec = pt_mv - _base_ref;
    W_pref_vec = _primary_Cref - _base_ref;
    Bmv_vec(_plane_ref) = 0;
    W_pref_vec(_plane_ref) = 0;
    normal_Sh = Bmv_vec.cross(W_pref_vec);
    norm_Sh = Bmv_vec/Bmv_vec.norm();
    robot_edp->Planar_angle(Bmv_vec,W_pref_vec,normal_Sh,_plane_ref,ang1);
    std::cout<<" Energy reducing contact ang1: "<<ang1<<std::endl;
    Matrix3d RotY;
    double rot_ang = 0.0;
    if(ang1>0)
    {
        rot_ang = -1*(0.7854-ang1);
        std::cout<<"rot ang: "<<rot_ang<<std::endl;
        RotY << cos(rot_ang), 0, sin(rot_ang),
                0, 1, 0,
                -sin(rot_ang), 0, cos(rot_ang);
        norm_Sh = RotY*norm_Sh;
    }
    else if(ang1<0)
    {
        rot_ang = -1*(0.7854-ang1);
        std::cout<<"rot ang: "<<rot_ang<<std::endl;
        RotY << cos(rot_ang), 0, sin(rot_ang),
                0, 1, 0,
                -sin(rot_ang), 0, cos(rot_ang);
        norm_Sh = RotY*norm_Sh;
    }
    else
    {
        rot_ang = -1*0.7854;
        std::cout<<"rot ang: "<<rot_ang<<std::endl;
        RotY << cos(rot_ang), 0, sin(rot_ang),
                0, 1, 0,
                -sin(rot_ang), 0, cos(rot_ang);
        norm_Sh = RotY*norm_Sh;
    }

    Bmv_vec = norm_Sh*max_len;
    pt_mv = _base_ref + Bmv_vec;
    Pos_ref = pt_mv;
    std::cout<<"Pos reference: "<<Pos_ref.transpose()<<std::endl;

    // Check the angle
    if(_sec_Crad<=p_Crad)
    {
        Vector3d H_B_vec(0.0,0.0,0.0), H_pref_vec(0.0,0.0,0.0), norm_h(0.0,0.0,0.0);
        double ang3;
        H_B_vec = _base_ref - pt_mv;
        H_pref_vec = _primary_Cref - pt_mv;
        H_B_vec(_plane_ref) = 0;
        H_pref_vec(_plane_ref) = 0;
        norm_h = H_B_vec.cross(H_pref_vec);
        robot_edp->Planar_angle(H_B_vec,H_pref_vec,norm_h,_plane_ref,ang3);
        std::cout<<"hand angle after energy reduction: "<<ang3<<std::endl;
        std::cout<<"Position reference: "<<Pos_ref.transpose()<<std::endl;
        if((ang3-1.5708)>=0.05)
        {
            rot_ang = -1*(ang3-1.5708);
            std::cout<<"rot ang: "<<rot_ang<<std::endl;
            RotY << cos(rot_ang), 0, sin(rot_ang),
                    0, 1, 0,
                    -sin(rot_ang), 0, cos(rot_ang);
            norm_Sh = RotY*norm_Sh;
        }
        else if((ang3-1.5708)<=-0.05)
        {
            rot_ang = -1*(ang3-1.5708);
            std::cout<<"rot ang: "<<rot_ang<<std::endl;
            RotY << cos(rot_ang), 0, sin(rot_ang),
                    0, 1, 0,
                    -sin(rot_ang), 0, cos(rot_ang);
            norm_Sh = RotY*norm_Sh;
        }
        else
        {
            std::cout<<"The angle is around 90 deg: "<<ang3;
        }

        Bmv_vec = norm_Sh*max_len;
        pt_mv = _base_ref + Bmv_vec;
        Pos_ref = pt_mv;

        H_B_vec = _base_ref - pt_mv;
        H_pref_vec = _primary_Cref - pt_mv;
        H_B_vec(_plane_ref) = 0;
        H_pref_vec(_plane_ref) = 0;
        norm_h = H_B_vec.cross(H_pref_vec);
        robot_edp->Planar_angle(H_B_vec,H_pref_vec,norm_h,_plane_ref,ang3);
        std::cout<<"hand angle after energy reduction (2nd verification): "<<ang3<<std::endl;
    }

    // Rolling Motion Preventing Contact
        Vector3d normal_Vel(0.0,0.0,0.0);
        robot_edp->Get_COG_Velocity(Qe_ref,Qde_ref,Vel_vec);
        Vector3d Up_ref_vec(0.0,0.0,0.0);
        if(_chain_ind==robMod_edp.GetBodyId("LSoftHand"))
          Up_ref_vec = pt_mv - CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,robMod_edp.GetBodyId("LShr"),loc_pos,true);
        else if(_chain_ind==robMod_edp.GetBodyId("RSoftHand"))
          Up_ref_vec = pt_mv - CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,robMod_edp.GetBodyId("RShr"),loc_pos,true);

        normal_Vel = Vel_vec.cross(Up_ref_vec);
    if(std::abs(Vel_vec(0))>=0.15)
    {
        robot_edp->Planar_angle(Vel_vec,Up_ref_vec,normal_Vel,_plane_ref,ang2);
    }
    else{
        ang2 = 0.0;
    }
    std::cout<<"ang2: "<<ang2<<std::endl;
    double alpha = -1.0;
    if((ang2>=0.01)&&(std::abs(Vel_vec(0))>=0.15))
    {
            rot_ang = alpha*(ang2);
        std::cout<<"rot ang: "<<rot_ang<<std::endl;
            RotY << cos(rot_ang), 0, sin(rot_ang),
                    0, 1, 0,
                    -sin(rot_ang), 0, cos(rot_ang);
            norm_Sh = RotY*norm_Sh;
            vel_cor = true;
    }

    Bmv_vec = norm_Sh*max_len;
    pt_mv = _base_ref + Bmv_vec;
    Pos_ref = pt_mv;
    //std::cout<<"Pos reference: "<<Pos_ref.transpose()<<std::endl;


    std::cout<<"Final position reference: "<<Pos_ref.transpose()<<std::endl;
    gen_func.end_block("position reference");
}

void Energy_Dist_PolyH::endEff_PosRef2(const Vector3d &_base_ref, const Vector3d &_primary_Cref,
                                       const double &_sec_Crad, const unsigned int &_chain_ind,
                                       const double &_plane_ref, Vector3d &Pos_ref)
{
    gen_func.start_block("position reference - method 2");
    std::cout<<"base: "<<_base_ref.transpose()<<std::endl;
    std::cout<<"primary con_ref: "<<_primary_Cref.transpose()<<std::endl;
    Vector3d pt_waist(0.0,0.0,0.0), pt_mv(0.0,0.0,0.0), loc_pos(0.0,0.0,0.0), normV(0.0,-1.0,0.0);
    double ang1, ang2, p_Crad, max_len;
    bool vel_cor = false;
    robot_edp->eucl_distance(_base_ref,_primary_Cref,p_Crad);
    max_len = _sec_Crad;

    pt_waist = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,robMod_edp.GetBodyId("Waist"),loc_pos,true);
    pt_mv = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,_chain_ind,loc_pos,true);
    std::cout<<"current hand pos: "<<pt_mv.transpose()<<std::endl;

    // Maximum Energy Reduction Contact
    Vector3d Bmv_vec(0.0,0.0,0.0), norm_Bmv(0.0,0.0,0.0), B_pref_vec(0.0,0.0,0.0), Vel_vec(0.0,0.0,0.0),
             normal_Pmv(0.0,0.0,0.0), max_Bmv_vec(0.0,0.0,0.0), pref_mv_vec(0.0,0.0,0.0), norm_cmp(1.0,0.0,0.0);

    norm_cmp = edp_dat[0].norm_cmp;
    normV = edp_dat[0].normV;
    Bmv_vec = pt_mv - _base_ref;
    B_pref_vec = _primary_Cref - _base_ref;

    Bmv_vec(_plane_ref) = 0;
    B_pref_vec(_plane_ref) = 0;

    norm_Bmv = Bmv_vec/Bmv_vec.norm();

    // Check the X location of hands wrt knee
    if(pt_mv(0)<_primary_Cref(0))
    {
        ang1 = gen_func.Get_planarAngle(B_pref_vec,Bmv_vec,B_pref_vec.cross(Bmv_vec),_plane_ref);
        std::cout<<"hand pos check wrt knee (angle): "<<ang1<<std::endl;
        norm_Bmv = gen_func.Get_rotMat(-1*ang1,edp_dat[0].polyg_Axis.c_str())*norm_Bmv;
    }
    else
    {
        std::cout<<"Hand is in front of the knee!!!"<<std::endl;
    }

    if(pt_mv(0)<_base_ref(0))
    {
        pt_mv(0) = _base_ref(0) + 0.05;
        Bmv_vec = pt_mv - _base_ref;
        Bmv_vec(_plane_ref) = 0;
        norm_Bmv = Bmv_vec/Bmv_vec.norm();
    }
    else
    {
        std::cout<<"Hand is in front of the knee!!!"<<std::endl;
    }
    std::cout<<"norm_Bmv: "<<norm_Bmv.transpose()<<std::endl;
    max_Bmv_vec = norm_Bmv*max_len;
    pt_mv = max_Bmv_vec + _base_ref;

    pref_mv_vec = pt_mv - _primary_Cref;
    ang1 = gen_func.Get_planarAngle(pref_mv_vec,norm_cmp,normV,_plane_ref);

    std::cout<<"max hand point: "<<pt_mv.transpose()<<std::endl;
    std::cout<<"pref_mv: "<<pref_mv_vec.transpose()<<std::endl;
    std::cout<<"norm_cmp: "<<norm_cmp.transpose()<<std::endl;
    std::cout<<"normV: "<<normV.transpose()<<std::endl;
    std::cout<<" Energy reducing contact ang1: "<<ang1<<std::endl;
    Matrix3d RotY;
    double rot_ang = 0.0, dist_thres = 0.025;
    double ini_diff = 0.0;
    ini_diff = pt_mv(2) - _primary_Cref(2);
    double rot_dir;
    if(edp_dat[0].polyg_Axis=="X")
        rot_dir = gen_func.signVal(normV(0));
    else
        rot_dir = gen_func.signVal(normV(1));

    rot_dir = rot_dir*gen_func.signVal(ang1);
    std::cout<<"Rot Axis: "<<edp_dat[0].polyg_Axis<<std::endl;
    std::cout<<"Rot dir: "<<rot_dir<<std::endl;
    std::cout<<"ini_diff: "<<ini_diff<<std::endl;

    if((pt_mv(2)-_primary_Cref(2))>=dist_thres)
      rot_ang = 0.0;
    else
    {
        double temp_ang = 0;
        temp_ang = ang1;
        for(unsigned int j=0; j<1; j++)
        {
            //rot_ang = rot_dir*(temp_ang);
            Vector3d temp_norm(0.0,0.0,0.0), temp_mv(0.0,0.0,0.0), temp_normPmv(0.0,0.0,0.0);
            if(j==0)
            {
                temp_ang = rot_dir*0.1;
                temp_norm = gen_func.Get_rotMat(temp_ang,edp_dat[0].polyg_Axis.c_str())*norm_Bmv;
                std::cout<<"sign of tmep_ang: "<<temp_ang<<std::endl;
                temp_mv = (temp_norm*max_len) + _base_ref;
                std::cout<<"after 0.1 rotation: "<<temp_mv.transpose()<<std::endl;
                temp_normPmv = (temp_mv - _primary_Cref)/((temp_mv-_primary_Cref).norm());
                //std::cout<<"Hand pref angle diff: "<<gen_func.Get_planarAngle(temp_normPmv,norm_cmp,normV,_plane_ref)<<std::endl;
            }

            //rot_ang = (rot_ang*0.1)/(std::abs(ang1-gen_func.Get_planarAngle(temp_normPmv,norm_cmp,normV,_plane_ref)));
            rot_ang = (std::abs(ini_diff)*0.1)/(std::abs(temp_mv(2)-pt_mv(2)));
            rot_ang = std::abs(ang1);
            std::cout<<"rot ang: "<<rot_dir*rot_ang<<std::endl;
            norm_Bmv = gen_func.Get_rotMat(rot_dir*rot_ang,edp_dat[0].polyg_Axis.c_str())*norm_Bmv;
            pt_mv = (norm_Bmv*max_len) + _base_ref;

            // check
            /*temp_normPmv = (pt_mv - _primary_Cref)/((pt_mv-_primary_Cref).norm());
            std::cout<<"Hand pref angle diff: "<<gen_func.Get_planarAngle(temp_normPmv,norm_cmp,normV,_plane_ref)<<std::endl;
            temp_ang = gen_func.Get_planarAngle(temp_normPmv,norm_cmp,normV,_plane_ref);
            if((temp_ang+ang_thres)<=0.0)
                break;*/
        }
    }
    std::cout<<"position reference (after energy reduction contact): "<<pt_mv.transpose()<<std::endl;

    // Rolling Motion Preventing Contact
    Vector3d normal_Vel(0.0,0.0,0.0);
    robot_edp->Get_COG_Velocity(Qe_ref,Qde_ref,Vel_vec);
    Vector3d Up_ref_vec(0.0,0.0,0.0);
    if(_chain_ind==robMod_edp.GetBodyId("LSoftHand"))
        Up_ref_vec = pt_mv - CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,robMod_edp.GetBodyId("LShr"),loc_pos,true);
    else if(_chain_ind==robMod_edp.GetBodyId("RSoftHand"))
        Up_ref_vec = pt_mv - CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,robMod_edp.GetBodyId("RShr"),loc_pos,true);

    Vector3d nB_mv_vec(0.0,0.0,0.0);
    nB_mv_vec = pt_mv - _base_ref;
    std::cout<<"CoG vel: "<<Vel_vec.transpose()<<std::endl;
    std::cout<<"nB_mv_vec: "<<nB_mv_vec.transpose()<<std::endl;
    if((std::abs(Vel_vec(0))>=0.15)||(std::abs(Vel_vec(1))>=0.15))
    {
        ang2 = gen_func.Get_planarAngle(Vel_vec,nB_mv_vec,normV,_plane_ref);
    }
    else
    {
        ang2 = 0.0;
    }
    std::cout<<"ang2: "<<ang2<<std::endl;

    double alpha = rot_dir*0.1;
    if((ang2>=0.01)&&((std::abs(Vel_vec(0))>=0.15)||(std::abs(Vel_vec(1))>=0.15)))
    {
        rot_ang = alpha*(ang2);
        std::cout<<"rot ang: "<<rot_ang<<std::endl;
        norm_Bmv = gen_func.Get_rotMat(rot_ang,edp_dat[0].polyg_Axis.c_str())*norm_Bmv;
        pt_mv =  (norm_Bmv*max_len) + _base_ref;
    } else
    {
        std::cout<<"Velocity vector is within contact !!!"<<std::endl;
    }
    //if(pt_mv(0)>1.8)
       //pt_mv(0) = 1.8;

    Pos_ref = pt_mv;
    std::cout<<"Position reference (after rolling prevention): "<<Pos_ref.transpose()<<std::endl;
}

void Energy_Dist_PolyH::endEff_PosRefX(const unsigned int &_eff_ID, const Vector3d &_base_ref, const Vector3d &_primary_Cref,
                                       const Vector3d &_cg_pos, const Vector3d &_cg_acc, const double &_sec_Crad,
                                       const unsigned int &_chain_ind, const double &_plane_ref, Vector3d &Pos_ref)
{
    gen_func.start_block("position reference - optimal method X");
    std::cout<<"base: "<<_base_ref.transpose()<<std::endl;
    std::cout<<"primary con_ref: "<<_primary_Cref.transpose()<<std::endl;
    Vector3d pt_waist(0.0,0.0,0.0), pt_mv(0.0,0.0,0.0), loc_pos(0.0,0.0,0.0), normV(0.0,-1.0,0.0);
    double ang1, ang2, p_Crad, max_len;
    bool vel_cor = false;
    std::string hand_name = robMod_edp.GetBodyName(edp_dat[0].mv_body[0]);
    robot_edp->eucl_distance(_base_ref,_primary_Cref,p_Crad);
    max_len = p_Crad*1.5;
    std::cout<<"max_len: "<<max_len<<std::endl;
    pt_mv = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,_chain_ind,loc_pos,true);
    std::cout<<"current hand pos: "<<pt_mv.transpose()<<std::endl;

    // Maximum Energy Reduction Contact
    Vector3d Bmv_vec(0.0,0.0,0.0), norm_Bmv(0.0,0.0,0.0), B_pref_vec(0.0,0.0,0.0), Vel_vec(0.0,0.0,0.0),
            normal_Pmv(0.0,0.0,0.0), max_Bmv_vec(0.0,0.0,0.0), pref_mv_vec(0.0,0.0,0.0), norm_cmp(1.0,0.0,0.0);

    norm_cmp = edp_dat[0].norm_cmp;
    normV = edp_dat[0].normV;
    Bmv_vec = pt_mv - _base_ref;
    B_pref_vec = _primary_Cref - _base_ref;
    Bmv_vec(_plane_ref) = 0;
    B_pref_vec(_plane_ref) = 0;
    norm_Bmv = Bmv_vec/Bmv_vec.norm();

    if(!opt_con_struct[0].con_param_received)
    {
    // Check the location of hand wrt knee
    // Check the X location of hands wrt knee
    if(pt_mv(0)<_primary_Cref(0))
    {
        ang1 = gen_func.Get_planarAngle(B_pref_vec,Bmv_vec,B_pref_vec.cross(Bmv_vec),_plane_ref);
        std::cout<<"hand pos check wrt knee (angle): "<<ang1<<std::endl;
        norm_Bmv = (gen_func.Get_rotMat(-1*ang1,edp_dat[0].polyg_Axis.c_str()).transpose())*norm_Bmv;
    }
    else
    {
        std::cout<<"Hand is in front of the knee!!!"<<std::endl;
    }

    if(pt_mv(0)<_base_ref(0))
    {
        pt_mv(0) = _base_ref(0) + 0.05;
        Bmv_vec = pt_mv - _base_ref;
        Bmv_vec(_plane_ref) = 0;
        norm_Bmv = Bmv_vec/Bmv_vec.norm();
    }
    else
    {
        std::cout<<"Hand is in front of the pelvis!!!"<<std::endl;
    }

    max_Bmv_vec = norm_Bmv*max_len;
    pt_mv = max_Bmv_vec + _base_ref;
    std::cout<<"Max hand contact pos: "<<pt_mv.transpose()<<std::endl;
    
    pref_mv_vec = pt_mv - _primary_Cref;
    pref_mv_vec(_plane_ref) = 0;
    ang1 = gen_func.Get_planarAngle(pref_mv_vec,norm_cmp,normV,_plane_ref);

    std::cout<<"pref_mv: "<<pref_mv_vec.transpose()<<std::endl;
    std::cout<<"norm_cmp: "<<norm_cmp.transpose()<<std::endl;
    std::cout<<"normV: "<<normV.transpose()<<std::endl;
    std::cout<<" Energy reducing contact ang1: "<<ang1<<std::endl;
    Matrix3d RotY;
    double rot_ang = 0.0, dist_thres = 0.15;
    double ini_diff = 0.0;
    ini_diff = pt_mv(2) - _primary_Cref(2);
    double rot_dir;
    rot_dir = -1;

    std::cout<<"Rot Axis: "<<edp_dat[0].polyg_Axis<<std::endl;
    std::cout<<"Rot dir: "<<rot_dir<<std::endl;
    std::cout<<"ini_diff: "<<ini_diff<<std::endl;

    if((ini_diff<=dist_thres)&&(ini_diff>0.0))
        rot_ang = 0.0;
    else
    {
        rot_ang = ang1*rot_dir;
        std::cout<<"rot_ang: "<<rot_ang<<std::endl;
        std::cout<<"before: "<<pref_mv_vec.transpose()<<std::endl;
        pref_mv_vec = gen_func.Get_rotMat(rot_ang,edp_dat[0].polyg_Axis.c_str()).transpose()*pref_mv_vec;
        std::cout<<"after: "<<pref_mv_vec.transpose()<<std::endl;
        pt_mv = pref_mv_vec+_primary_Cref;
        pt_mv(_plane_ref) = 0;
    }
    std::cout<<"position reference (knee plane projection): "<<pt_mv.transpose()<<std::endl;

    // Extend hand to max in x direction
    if(_eff_ID==0)
    {
    Vector3d v1(0.0,0.0,0.0), v2(0.0,0.0,0.0);
    v1 = _base_ref; v2 = pt_mv;
    v1(_plane_ref) = 0; v2(_plane_ref) = 0;
    double h_dist = 0.0;
    robot_edp->eucl_distance(v1,v2,h_dist);
    for (unsigned int k=0; k<3; k++)
    {
        Bmv_vec = pt_mv - _base_ref;
        Bmv_vec(_plane_ref) = 0;
        norm_Bmv = Bmv_vec/Bmv_vec.norm();
        Vector3d temp_pt_mv(0.0,0.0,0.0);
        temp_pt_mv = (norm_Bmv*max_len) + _base_ref;
        temp_pt_mv(_plane_ref) = 0;

        if((temp_pt_mv(2)-_primary_Cref(2))<0)
        {
            double ang3 = 0.0;
            ang3 = gen_func.Get_planarAngle((temp_pt_mv-pt_mv),norm_cmp,normV,_plane_ref);
            temp_pt_mv = (gen_func.Get_rotMat(-1*ang3,edp_dat[0].polyg_Axis.c_str()).transpose()*(temp_pt_mv-pt_mv)) + pt_mv;
            pt_mv = temp_pt_mv;
        }
        std::cout<<"maxX pos loop: "<<k<<std::endl;
        std::cout<<pt_mv.transpose()<<std::endl;
        if((pt_mv-v1).norm()>=max_len)
            break;
    }
    }
    }
    else
    {
      // Optimal contact position
      pt_mv = _primary_Cref;
      pt_mv(0) = opt_con_struct[0].xPos;
      pt_mv(1) = _base_ref(1);     
      pt_mv(2) = _primary_Cref(2);
      pt_mv = gen_func.Get_rotMat(0.15,"Z")*pt_mv;
    }
    
    Pos_ref = pt_mv;
    std::cout<<"Position reference (after x extension): "<<Pos_ref.transpose()<<std::endl;

    gen_func.end_block("position reference - optimal method X");
}

void Energy_Dist_PolyH::endEff_PosRefB(const unsigned int &_eff_ID, const Vector3d &_base_ref,
                                       const Vector3d &_primary_Cref, const double &_sec_Crad,
                                       const unsigned int &_chain_ind, const double &_plane_ref, Vector3d &Pos_ref)
{
    gen_func.start_block("position reference - optimal method B");
    std::cout<<"base: "<<_base_ref.transpose()<<std::endl;
    std::cout<<"primary con_ref: "<<_primary_Cref.transpose()<<std::endl;
    Vector3d pt_waist(0.0,0.0,0.0), pt_mv(0.0,0.0,0.0), loc_pos(0.0,0.0,0.0), normV(0.0,-1.0,0.0);
    double ang1, ang2, p_Crad, max_len;
    bool vel_cor = false;
    // std::string hand_name = robMod_edp.GetBodyName(edp_dat[0].mv_body[0]);
    robot_edp->eucl_distance(_base_ref,_primary_Cref,p_Crad);
    max_len = p_Crad;  
    std::cout<<"max_len: "<<max_len<<std::endl;
    pt_mv = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,_chain_ind,loc_pos,true);
    std::cout<<"current hand pos: "<<pt_mv.transpose()<<std::endl;

    // Maximum Energy Reduction Contact
    Vector3d Bmv_vec(0.0,0.0,0.0), norm_Bmv(0.0,0.0,0.0), B_pref_vec(0.0,0.0,0.0), Vel_vec(0.0,0.0,0.0),
            normal_Pmv(0.0,0.0,0.0), max_Bmv_vec(0.0,0.0,0.0), pref_mv_vec(0.0,0.0,0.0), norm_cmp(1.0,0.0,0.0);

    if(_eff_ID==0)
    {
    norm_cmp = edp_dat[0].norm_cmp;
    normV = edp_dat[0].normV;
    Bmv_vec = pt_mv - _base_ref;
    B_pref_vec = _primary_Cref - _base_ref;
    Bmv_vec(_plane_ref) = 0;
    B_pref_vec(_plane_ref) = 0;
    norm_Bmv = Bmv_vec/Bmv_vec.norm();

    // Check the location of hand wrt knee
    // Check the X location of hands wrt knee
    if(pt_mv(0)>_primary_Cref(0))
    {
        ang1 = gen_func.Get_planarAngle(B_pref_vec,Bmv_vec,B_pref_vec.cross(Bmv_vec),_plane_ref);
        std::cout<<"hand pos check wrt knee (angle): "<<ang1<<std::endl;
        norm_Bmv = (gen_func.Get_rotMat(-1*ang1,edp_dat[0].polyg_Axis.c_str()).transpose())*norm_Bmv;
    }
    else
    {
        std::cout<<"Hand is behind the knee!!!"<<std::endl;
    }

    /*if(pt_mv(0)>_base_ref(0))
    {
        pt_mv(0) = _base_ref(0) - 0.05;
        Bmv_vec = pt_mv - _base_ref;
        Bmv_vec(_plane_ref) = 0;
        norm_Bmv = Bmv_vec/Bmv_vec.norm();
    }
    else
    {
        std::cout<<"Hand is behind the pelvis!!!"<<std::endl;
    }*/
    std::cout<<"plane_ref: "<<_plane_ref<<std::endl;
    max_Bmv_vec = norm_Bmv*max_len;
    pt_mv = max_Bmv_vec + _base_ref;
    std::cout<<"Max hand contact pos: "<<pt_mv.transpose()<<std::endl;

    Vector3d temp_pCon(0.0,0.0,0.0);
    temp_pCon = _primary_Cref;
    temp_pCon(2) = temp_pCon(2) + 0.025;
    pref_mv_vec = pt_mv - temp_pCon;
    pref_mv_vec(_plane_ref) = 0;
    ang1 = gen_func.Get_planarAngle(pref_mv_vec,norm_cmp,normV,_plane_ref);

    std::cout<<"pref_mv: "<<pref_mv_vec.transpose()<<std::endl;
    std::cout<<"norm_cmp: "<<norm_cmp.transpose()<<std::endl;
    std::cout<<"normV: "<<normV.transpose()<<std::endl;
    std::cout<<" Energy reducing contact ang1: "<<ang1<<std::endl;
    Matrix3d RotY;
    double rot_ang = 0.0, dist_thres = 0.05;
    double ini_diff = 0.0;
    ini_diff = pt_mv(2) - _primary_Cref(2);
    double rot_dir;
    rot_dir = 1;

    std::cout<<"Rot Axis: "<<edp_dat[0].polyg_Axis<<std::endl;
    std::cout<<"Rot dir: "<<rot_dir<<std::endl;
    std::cout<<"ini_diff: "<<ini_diff<<std::endl;

    if((ini_diff<=dist_thres))
        rot_ang = 0.0;
    else
    {
        rot_ang = ang1*rot_dir;
        std::cout<<"rot_ang: "<<rot_ang<<std::endl;
        std::cout<<"before: "<<pref_mv_vec.transpose()<<std::endl;
        pref_mv_vec = gen_func.Get_rotMat(rot_ang,edp_dat[0].polyg_Axis.c_str()).transpose()*pref_mv_vec;
        std::cout<<"after: "<<pref_mv_vec.transpose()<<std::endl;
        pt_mv = pref_mv_vec+temp_pCon;
        pt_mv(_plane_ref) = 0;
    }
    std::cout<<"position reference (knee plane projection): "<<pt_mv.transpose()<<std::endl;
    pt_mv(1) = _primary_Cref(1) + 0.15;
    /*Vector3d bk_ctrl_pos(0.0,0.0,0.0);
        bk_ctrl_pos = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,edp_dat[0].mvback_ID[0],loc_pos,true);
        if(pt_mv(0)<bk_ctrl_pos(0))
            pt_mv(0) = bk_ctrl_pos(0);*/
    }
    else
    {
        pt_mv(0) = _base_ref(0) + 0.5;
        pt_mv(2) = _base_ref(2) + 0.25;
    }
    Pos_ref = pt_mv;
    gen_func.end_block("position reference - method B");
}

void Energy_Dist_PolyH::endEff_PosRefY(const Vector3d &_base_ref, const Vector3d &_primary_Cref,
                                       const double &_sec_Crad, const unsigned int &_chain_ind,
                                       const double &_plane_ref, Vector3d &Pos_ref)
{
    gen_func.start_block("position reference - method Y");
    std::cout<<"base: "<<_base_ref.transpose()<<std::endl;
    std::cout<<"primary con_ref: "<<_primary_Cref.transpose()<<std::endl;
    Vector3d pt_waist(0.0,0.0,0.0), pt_mv(0.0,0.0,0.0), loc_pos(0.0,0.0,0.0), normV(0.0,-1.0,0.0);
    double ang1, ang2, p_Crad, max_len;
    bool vel_cor = false;
    std::string hand_name = robMod_edp.GetBodyName(edp_dat[0].mv_body[0]);
    robot_edp->eucl_distance(_base_ref,_primary_Cref,p_Crad);
    max_len = p_Crad*1.25;
    std::cout<<"max_len: "<<max_len<<std::endl;
    pt_waist = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,robMod_edp.GetBodyId("Waist"),loc_pos,true);
    pt_mv = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,_chain_ind,loc_pos,true);
    std::cout<<"current hand pos: "<<pt_mv.transpose()<<std::endl;

    // Maximum Energy Reduction Contact
    Vector3d Bmv_vec(0.0,0.0,0.0), norm_Bmv(0.0,0.0,0.0), B_pref_vec(0.0,0.0,0.0), Vel_vec(0.0,0.0,0.0),
            normal_Pmv(0.0,0.0,0.0), max_Bmv_vec(0.0,0.0,0.0), pref_mv_vec(0.0,0.0,0.0), norm_cmp(1.0,0.0,0.0);

    norm_cmp = edp_dat[0].norm_cmp;
    normV = edp_dat[0].normV;
    Bmv_vec = pt_mv - _base_ref;
    B_pref_vec = _primary_Cref - _base_ref;
    Bmv_vec(_plane_ref) = 0;
    B_pref_vec(_plane_ref) = 0;

    norm_Bmv = Bmv_vec/Bmv_vec.norm();

    // Check the location of hand wrt knee
    if(((pt_mv(1)<_primary_Cref(1))&&(hand_name=="LSoftHand"))||((pt_mv(1)>_primary_Cref(1))&&(hand_name=="RSoftHand")))
    {
        ang1 = gen_func.Get_planarAngle(B_pref_vec,Bmv_vec,B_pref_vec.cross(Bmv_vec),_plane_ref);
        std::cout<<"hand pos check wrt knee (angle): "<<ang1<<std::endl;
        norm_Bmv = gen_func.Get_rotMat(-1*ang1,edp_dat[0].polyg_Axis.c_str())*norm_Bmv;
    }
    else
    {
        std::cout<<"Hand is outside knee!!!"<<std::endl;
    }


    max_Bmv_vec = norm_Bmv*max_len;
    pt_mv = max_Bmv_vec + _base_ref;

    pref_mv_vec = pt_mv - _primary_Cref;
    ang1 = gen_func.Get_planarAngle(pref_mv_vec,norm_cmp,normV,_plane_ref);

    std::cout<<"max hand point: "<<pt_mv.transpose()<<std::endl;
    std::cout<<"pref_mv: "<<pref_mv_vec.transpose()<<std::endl;
    std::cout<<"norm_cmp: "<<norm_cmp.transpose()<<std::endl;
    std::cout<<"normV: "<<normV.transpose()<<std::endl;
    std::cout<<" Energy reducing contact ang1: "<<ang1<<std::endl;
    Matrix3d RotY;
    double rot_ang = 0.0, dist_thres = 0.15;
    double ini_diff = 0.0;
    ini_diff = pt_mv(2) - _primary_Cref(2);
    double rot_dir;
    if(edp_dat[0].polyg_Axis=="X")
        rot_dir = gen_func.signVal(normV(0));
    else
        rot_dir = gen_func.signVal(normV(1));

    rot_dir = 1;
    std::cout<<"Rot Axis: "<<edp_dat[0].polyg_Axis<<std::endl;
    std::cout<<"Rot dir: "<<rot_dir<<std::endl;
    std::cout<<"ini_diff: "<<ini_diff<<std::endl;

    if((ini_diff<=dist_thres)&&(ini_diff>0.0))
        rot_ang = 0.0;
    else
    {
        rot_ang = ang1*rot_dir;
        std::cout<<"rot_ang: "<<rot_ang<<std::endl;
        std::cout<<"before: "<<pref_mv_vec.transpose()<<std::endl;
        pref_mv_vec = gen_func.Get_rotMat(rot_ang,edp_dat[0].polyg_Axis.c_str()).transpose()*pref_mv_vec;
        std::cout<<"after: "<<pref_mv_vec.transpose()<<std::endl;
        pt_mv = pref_mv_vec+_primary_Cref;
        pt_mv(_plane_ref) = 0;
    }

    Pos_ref = pt_mv;
    Pos_ref(0) = _primary_Cref(0)+0.2;
    //Pos_ref(1) = Pos_ref(1) + gen_func.signVal(Pos_ref(1))*0.3;
    std::cout<<"position reference (after energy reduction contact): "<<Pos_ref.transpose()<<std::endl;
    gen_func.end_block("position reference - method Y");
}


void Energy_Dist_PolyH::endEff_Fpolyg(const unsigned int &_eff_ID, const unsigned int &_chain_ind,
                                      const Vector3d &_plane_normal, const double &_angle,
                                      const Vector3d & _prime_ref, Vector3d &_pos_ref)
{
 Vector3d max_pos(0.0,0.0,0.0), body_loc_pos(0.0,0.0,0.0), temp_P1(0.0,0.0,0.0), temp_P2(0.0,0.0,0.0);
    double lnk_length = 0;
    unsigned int minInd;
    Matrix3d Ort_Mat;
 VectorXd tempQ;
    tempQ = VectorXd::Zero(robMod_edp.dof_count);
    temp_P1 = CalcBodyToBaseCoordinates(robMod_edp,tempQ,edp_dat[_eff_ID].mv_body[_chain_ind-1],body_loc_pos,true);
    temp_P2 = CalcBodyToBaseCoordinates(robMod_edp,tempQ,edp_dat[_eff_ID].mv_body[_chain_ind],body_loc_pos,true);
    robot_edp->eucl_distance(temp_P1,temp_P2,lnk_length);

    max_pos = _prime_ref;
    //max_pos(1) = max_pos(1) + lnk_length;
    std::cout<<"prime ref: "<<max_pos.transpose()<<std::endl;
    edp_dat[0].fall_ang.array().abs().minCoeff(&minInd);
    if(minInd==0)
    {
        if(robMod_edp.GetBodyName(edp_dat[_eff_ID].mv_body[0])=="LSoftHand")
            max_pos = max_pos + (lnk_length*edp_dat[0].normV);
        else
            max_pos = max_pos + (-1.0*lnk_length*edp_dat[0].normV);
    }
    else
    {
        if(robMod_edp.GetBodyName(edp_dat[_eff_ID].mv_body[0])=="LSoftHand")
            max_pos = max_pos + (lnk_length*edp_dat[0].norm_cmp);
        else
            max_pos = max_pos + (lnk_length*edp_dat[0].norm_cmp);
    }

    std::cout<<"Max pos: "<<max_pos.transpose()<<std::endl;
    max_pos = max_pos - _prime_ref;
    robot_edp->Axis_ang_Mat(_plane_normal,_angle,Ort_Mat);
    _pos_ref = Ort_Mat*max_pos;
    _pos_ref = _pos_ref + _prime_ref;
    std::cout<<"reference position: "<<_pos_ref.transpose()<<std::endl;
}

void Energy_Dist_PolyH::endEff_Fpolyg2(const unsigned int &_eff_ID, const unsigned int &_chain_ind,
                                       const Vector3d &_plane_normal, const double &_angle, const Vector3d &_prime_ref,
                                       Vector3d &_pos_ref)
{
    Vector3d max_pos(0.0,0.0,0.0), body_loc_pos(0.0,0.0,0.0), temp_P1(0.0,0.0,0.0), temp_P2(0.0,0.0,0.0), waistMot(0.0,0.0,0.0);
    double lnk_length = 0;
    unsigned int minInd;
    Matrix3d Ort_Mat;
    VectorXd tempQ;
    tempQ = VectorXd::Zero(robMod_edp.dof_count);
    temp_P1 = CalcBodyToBaseCoordinates(robMod_edp,tempQ,edp_dat[_eff_ID].mv_body[_chain_ind-1],body_loc_pos,true);
    temp_P2 = CalcBodyToBaseCoordinates(robMod_edp,tempQ,edp_dat[_eff_ID].mv_body[_chain_ind],body_loc_pos,true);
    robot_edp->eucl_distance(temp_P1,temp_P2,lnk_length);

    waistMot = CalcBodyToBaseCoordinates(robMod_edp,tempQ,robMod_edp.GetBodyId("DWS"),body_loc_pos,true);
  
    
    max_pos = _prime_ref;
    //max_pos(1) = max_pos(1) + lnk_length;
    std::cout<<"prime ref: "<<max_pos.transpose()<<std::endl;
    edp_dat[0].fall_ang.array().abs().minCoeff(&minInd);
    if(minInd==0)
    {
        if(robMod_edp.GetBodyName(edp_dat[_eff_ID].mv_body[0])=="LSoftHand")
            max_pos = max_pos + (lnk_length*edp_dat[0].norm_cmp);
        else
            max_pos = max_pos + (-1.0*lnk_length*edp_dat[0].normV);
    }
    else
    {
        if(robMod_edp.GetBodyName(edp_dat[_eff_ID].mv_body[0])=="LSoftHand")
            max_pos = max_pos + (lnk_length*edp_dat[0].norm_cmp);
        else
            max_pos = max_pos + (lnk_length*edp_dat[0].norm_cmp);
    }

    std::cout<<"Max pos: "<<max_pos.transpose()<<std::endl;
    /*if(robMod_edp.GetBodyName(edp_dat[_eff_ID].mv_body[_chain_ind])=="LShr")
      lnk_length = 0.8*lnk_length;
    else
      lnk_length = 0.9*lnk_length;*/
    max_pos = max_pos - _prime_ref;
    max_pos = max_pos/max_pos.norm();
    max_pos = gen_func.Get_rotMat(-1*_angle,"Y")*max_pos;
    std::cout<<"After Y rotation: "<<max_pos.transpose()<<std::endl;
    max_pos = gen_func.Get_rotMat(0.15,"Z")*max_pos;
    std::cout<<"After Z rotation: "<<max_pos.transpose()<<std::endl;
    _pos_ref = (max_pos*lnk_length*0.9) + _prime_ref;
    std::cout<<"reference position: "<<_pos_ref.transpose()<<std::endl;
    temp_P1 = _pos_ref-_prime_ref;
    std::cout<<"length of link: "<<temp_P1.norm()<<std::endl;
}

bool Energy_Dist_PolyH::offset_PCon(const Vector3d &_base_ref, const Vector3d &_cog_vel)
{
    gen_func.start_block("offset primary contact");
    Vector3d B_sCon(0.0,0.0,0.0), B_pCon(0.0,0.0,0.0), normV(0.0,0.0,1.0);
    bool pCon_rot = false;
    double ang_sC_vel = 0.0;
    B_sCon = edp_dat[0].eff_MaxPos[1] - _base_ref;

    ang_sC_vel = gen_func.Get_planarAngle(B_sCon,_cog_vel,normV,2);
    std::cout<<"angle between cog & hand contact: "<<ang_sC_vel<<std::endl;
    if(robMod_edp.GetBodyName(edp_dat[0].mv_body[0])=="LSoftHand")
    {
        if(ang_sC_vel<0)
        {
            for(unsigned int k=0; k<edp_dat[0].eff_MaxPos.size();k++)
            {
                B_pCon = edp_dat[0].eff_MaxPos[k] - _base_ref;
                edp_dat[0].eff_MaxPos[k] = (gen_func.Get_rotMat(1.5*ang_sC_vel,"Z")*B_pCon) + _base_ref;
                std::cout<<"Contact [L] (after rot): "<<edp_dat[0].eff_MaxPos[k].transpose()<<std::endl;
            }
            pCon_rot = true;
        }
    }
    else if(robMod_edp.GetBodyName(edp_dat[0].mv_body[0])=="RSoftHand")
    {
        if(ang_sC_vel>0)
        {
            for(unsigned int k=0; k<edp_dat[0].eff_MaxPos.size();k++)
            {
                B_pCon = edp_dat[0].eff_MaxPos[k] - _base_ref;
                edp_dat[0].eff_MaxPos[k] = (gen_func.Get_rotMat(1.5*ang_sC_vel,"Z")*B_pCon) + _base_ref;
                std::cout<<"Contact [R] (after rot): "<<edp_dat[0].eff_MaxPos[k].transpose()<<std::endl;
            }
            pCon_rot = true;
        }
    }
    else
    {
        std::cout<<"No valid body chosen !!!"<<std::endl;
    }

    gen_func.end_block("offset primary contact");
    return (pCon_rot);
}

bool Energy_Dist_PolyH::offset_PCon2(const Vector3d &_base_ref, const Vector3d &_cog_vel, const Vector3d &_sec_Con,
                                     Vector3d &_prim_Con)
{
    gen_func.start_block("offset primary contact");
    Vector3d B_sCon(0.0,0.0,0.0), B_pCon(0.0,0.0,0.0), normV(0.0,0.0,1.0);
    bool pCon_rot = false;
    double ang_sC_vel = 0.0;
    B_sCon = _sec_Con - _base_ref;
    B_pCon = _prim_Con - _base_ref;
    ang_sC_vel = gen_func.Get_planarAngle(B_sCon,_cog_vel,normV,2);

    if(robMod_edp.GetBodyName(edp_dat[0].mv_body[0])=="LSoftHand")
        if(ang_sC_vel<0)
        {
            _prim_Con = (gen_func.Get_rotMat(ang_sC_vel,"Z")*B_pCon) + _base_ref;
            std::cout<<"Contact [L] (after rot): "<<_prim_Con.transpose()<<std::endl;
            pCon_rot = true;
        }
        else if(robMod_edp.GetBodyName(edp_dat[0].mv_body[0])=="RSoftHand")
            if(ang_sC_vel>0)
            {
                _prim_Con = (gen_func.Get_rotMat(ang_sC_vel,"Z")*B_pCon) + _base_ref;
                std::cout<<"Contact [R] (after rot): "<<_prim_Con.transpose()<<std::endl;
                pCon_rot = true;
            }
    gen_func.end_block("offset primary contact");
    return (pCon_rot);
}

void Energy_Dist_PolyH::rot_UBody_polyg(const Vector3d &_base_ref)
{
  gen_func.start_block("rotate upper body polygon");
    Vector3d temp_vec(0.0,0.0,0.0);
    unsigned int minInd = 0;
    edp_dat[0].fall_ang.array().abs().minCoeff(&minInd);
  double _angle = edp_dat[0].fall_ang(minInd);
  std::cout<<"Fall angle: "<<_angle<<std::endl;
    for(unsigned int k=0; k<edp_dat[0].eff_MaxPos.size();k++)
    {
        temp_vec = edp_dat[0].eff_MaxPos[k] - _base_ref;
        edp_dat[0].eff_MaxPos[k] = (gen_func.Get_rotMat(_angle,"Z")*temp_vec) + _base_ref;
        std::cout<<"Contact [L] (after fall angle rot): "<<edp_dat[0].eff_MaxPos[k].transpose()<<std::endl;
    }

    gen_func.end_block("rotate upper body polygon");
}

void Energy_Dist_PolyH::roll_prev_con(const Vector3d &_cg_pos, const Vector3d &_cg_acc, const Vector3d &_cur_hpos,
                                      const Vector3d &_primary_Cref, double &_absX_hpos)
{
    double neg_M = 0.0, pos_M = 0.0, Fx = 0.0, Fz = 0.0;
    double z_acc = 0.0, x_acc = _cg_acc(0);
    double robMass = 0.0;
    Vector3d cur_hpos(0.0,0.0,0.0), fCon(0.0,0.0,0.0), relPos(0.0,0.0,0.0);
    if(robMod_edp.GetBodyName(edp_dat[0].mv_body[0])=="LSoftHand")
        fCon = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,robMod_edp.GetBodyId("l_sole"),relPos,true);
    else if(robMod_edp.GetBodyName(edp_dat[0].mv_body[0])=="RSoftHand")
        fCon = CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,robMod_edp.GetBodyId("r_sole"),relPos,true);
    else
        std::cout<<"No moving contact found!!!"<<std::endl;

    if(fCon(2)>_primary_Cref(2))
        fCon = _primary_Cref;

    cur_hpos = _cur_hpos;
    _absX_hpos = 0.0;
    if(cur_hpos(0)<_cg_pos(0))
    {
        cur_hpos(0) = _cg_pos(0) + 0.1;
        _absX_hpos = 0.1;
    }

    Math::Vector3d tempPos(0.0,0.0,0.0);
    RigidBodyDynamics::Utils::CalcCenterOfMass(robMod_edp,Qe_ref,Qde_ref,robMass,tempPos,NULL,NULL,true);
    z_acc = z_acc + -1*_cg_acc(2);
    Fx = robMass*x_acc;
    Fz = robMass*z_acc;
    neg_M = (Fx*(_cg_pos(2)-fCon(2)))+(Fz*(_cg_pos(0)-fCon(0)));
    pos_M = (Fz*(cur_hpos(0)-_cg_pos(0)));
    if(neg_M>pos_M)
    _absX_hpos = _absX_hpos + (neg_M/(robMass*z_acc));
    if((_absX_hpos<0)||(z_acc<0))
    {
        _absX_hpos = abs_Xprev_pos;
    }
    else
    {
        std::cout<<"prev pos!!"<<std::endl;
        abs_Xprev_pos = _absX_hpos;
    }

    std::cout<<"z_acc: "<<z_acc<<std::endl;
    std::cout<<"desired hand Xpos: "<<_absX_hpos<<std::endl;
    cur_hpos(0) = cur_hpos(0) + _absX_hpos;
    std::cout<<"target hand pos: "<<cur_hpos.transpose()<<std::endl;
}

void Energy_Dist_PolyH::rot_planeCon(const double &_angle, const Vector3d &_base_ref, const char *_axis)
{
    gen_func.start_block("rotate plane contact");
    Vector3d temp_vec(0.0,0.0,0.0);
    double rot_ang = 0.0;
    for(unsigned int k=1; k<edp_dat[0].eff_MaxPos.size();k++)
    {
      //if(k==1)
      //{
	Vector3d v1(0.0,0.0,0.0), v2(0.0,0.0,0.0), v3(0.96, 0.26, 0.0);
	v1 = edp_dat[0].eff_MaxPos[k];
	v2 = edp_dat[0].eff_MaxPos[0];
	rot_ang = gen_func.Get_planarAngle(v1-v2,v3,v3.cross(v1-v2),2);
	std::cout<<"rotate angle: "<<rot_ang<<std::endl;
      //}
        temp_vec = edp_dat[0].eff_MaxPos[k] - edp_dat[0].eff_MaxPos[0];
        //edp_dat[0].eff_MaxPos[k] = (gen_func.Get_rotMat(_angle,"Z")*temp_vec) + edp_dat[0].eff_MaxPos[0];
	edp_dat[0].eff_MaxPos[k] = (gen_func.Get_rotMat(rot_ang,"Z")*temp_vec) + edp_dat[0].eff_MaxPos[0];
	//if((edp_dat[0].eff_MaxPos[k](1)<0)&&(edp_dat[0].eff_MaxPos[k](1)<_base_ref(1)))
	  //edp_dat[0].eff_MaxPos[k](1) = _base_ref(1);
        std::cout<<"Contact [L] (after plane rot): "<<edp_dat[0].eff_MaxPos[k].transpose()<<std::endl;
    }

    gen_func.end_block("rotate plane contact");

}

void Energy_Dist_PolyH::max_endEffPos()
{
    VectorXd q_loc = VectorXd::Zero(robMod_edp.dof_count);
    std::string right_endEff[] = {"r_foot_upper_left_link","base_link","RShr","RSoftHand"};
    Vector3d pt1(0.0,0.0,0.0), pt2(0.0,0.0,0.0), loc_pos(0.0,0.0,0.0);
    q_loc<< 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            -0.05, 0.0, -0.50, 1.0, -0.45, 0.05,
            0.05, 0.0, -0.50, 1.0, -0.45, -0.05,
            0.0, 0.1, 0.0, 0.0, 0.0, 0.0,
            -0.15, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.15,
            0.0, 0.0, 0.0;

    // right hand max length
    pt1 = CalcBodyToBaseCoordinates(robMod_edp,q_loc,robMod_edp.GetBodyId("RShr"),loc_pos,true);
    pt2 = CalcBodyToBaseCoordinates(robMod_edp,q_loc,robMod_edp.GetBodyId("RSoftHand"),loc_pos,true);
    robot_edp->eucl_distance(pt1,pt2,rarm_len);
    std::cout<<"pt1: "<<pt1.transpose()<<std::endl;
    std::cout<<"pt2: "<<pt2.transpose()<<std::endl;
    std::cout<<"right arm length: "<<rarm_len<<std::endl;

    // left hand max length
    pt1 = CalcBodyToBaseCoordinates(robMod_edp,q_loc,robMod_edp.GetBodyId("LShr"),loc_pos,true);
    pt2 = CalcBodyToBaseCoordinates(robMod_edp,q_loc,robMod_edp.GetBodyId("LSoftHand"),loc_pos,true);
    robot_edp->eucl_distance(pt1,pt2,larm_len);
    std::cout<<"pt1: "<<pt1.transpose()<<std::endl;
    std::cout<<"pt2: "<<pt2.transpose()<<std::endl;
    std::cout<<"left arm length: "<<larm_len<<std::endl;
}

void Energy_Dist_PolyH::edist_cart_traj_gen(const Vector3d &_pos_ref, const Vector3d &_pos_cur, const double &_cur_time)
{
    gen_func.start_block("cartesian trajectory generator");
    Vector3d body_loc_pos(0.0,0.0,0.0);
    std::vector<double> time_vec;
    std::vector<Vector3d> pos_vec;
    double hand_traj_Dt = 0.3;
    double cur_dt = 0;
    
    time_vec.clear();
    time_vec.push_back(0);
    time_vec.push_back(hand_traj_Dt);
    for(unsigned int kk=0;kk<edp_dat[0].mv_body.size();kk++)
    {
       if(edp_dat[0].Ctraj_pos_vec.size()<=3)
       {
         edp_dat[0].Ctraj_pos_vec.push_back(CalcBodyToBaseCoordinates(robMod_edp,Qe_ref,edp_dat[0].mv_body[kk],
                                                    body_loc_pos,true));
       }
       pos_vec.push_back(edp_dat[0].Ctraj_pos_vec[kk]);
       pos_vec.push_back(edp_dat[0].pos_ref[kk]);
       
       cubic_func->gen_cubic_cart_via(time_vec,pos_vec,robMod_edp.GetBodyName(edp_dat[0].mv_body[kk]));
       pos_vec.clear();       
    }
   
    
   /* if(_cur_time>hand_traj_Dt)
      cur_dt = hand_traj_Dt;
    else
      cur_dt = _cur_time;
    cubic_func->get_cart_traj(cur_dt,robMod_edp.GetBodyName(edp_dat[0].mv_body[0]),_int_pos_ref,_int_vel_ref);
    std::cout<<"current time: "<<cur_dt<<std::endl;
    std::cout<<"pos: "<<_int_pos_ref.transpose()<<std::endl;
    std::cout<<"vel: "<<_int_vel_ref.transpose()<<std::endl;*/
    time_vec.clear();
    pos_vec.clear();
    gen_func.end_block("cartesian trajectory generator");
}

void Energy_Dist_PolyH::edist_ort_traj_gen(const Matrix3d &_ini_Rot, const Matrix3d &_des_Rot, const double &_cur_time)
{
    gen_func.start_block("Orientation trajectory");
    Vector2d time_vec;
    double hand_traj_Dt = 0.3;
    double cur_dt = 0;
    
    time_vec<<0,hand_traj_Dt;
        
    cubic_func->quat_spline_init(robMod_edp.GetBodyName(edp_dat[0].mv_body[0]),_ini_Rot,_des_Rot,time_vec);
    //std::cout<<"ini_Rot: "<<_ini_Rot<<std::endl;
    //std::cout<<"des Rot: "<<_des_Rot<<std::endl;
    /*if(_cur_time>hand_traj_Dt)
      cur_dt = hand_traj_Dt;
    else
      cur_dt = _cur_time;
    
    cubic_func->quat_spline_interpolate(cur_dt,robMod_edp.GetBodyName(edp_dat[0].mv_body[0]),_dt_Rot);
    std::cout<<"current time: "<<cur_dt<<std::endl;
    std::cout<<"dt rotation: "<<_dt_Rot<<std::endl;*/
    gen_func.end_block("Orientation trajectory");
}

void Energy_Dist_PolyH::edist_traj_int(const double &_cur_time, std::vector<Vector3d> &_int_pos, std::vector<Vector3d> &_int_vel, Matrix3d& _int_Rot)
{
    gen_func.start_block("energy dist: interpolation call");
    double hand_traj_Dt = 0.3;
    double cur_dt = 0;
    Vector3d temp_pos(0.0,0.0,0.0), temp_vel(0.0,0.0,0.0);
    std::cout<<"real time: "<<cur_dt<<std::endl;
     if(_cur_time>hand_traj_Dt)
      cur_dt = hand_traj_Dt;
    else
      cur_dt = _cur_time;
    std::cout<<"current time: "<<cur_dt<<std::endl;
    for(unsigned int kk=0; kk<edp_dat[0].mv_body.size();kk++)
    {
      cubic_func->get_cart_traj(cur_dt,robMod_edp.GetBodyName(edp_dat[0].mv_body[kk]),temp_pos,temp_vel);      
      _int_pos.push_back(temp_pos);
      _int_vel.push_back(temp_vel);
      std::cout<<"pos: "<<temp_pos.transpose()<<std::endl;
      std::cout<<"vel: "<<temp_vel.transpose()<<std::endl;
    }      
    
    if(_cur_time>0.3)
      cur_dt = 0.3;
    else
      cur_dt = _cur_time;
    cubic_func->quat_spline_interpolate(cur_dt,robMod_edp.GetBodyName(edp_dat[0].mv_body[0]),_int_Rot);
      
    
    //std::cout<<"rot: "<<_int_Rot<<std::endl;    
    gen_func.end_block("energy dist: interpolation call");
}
