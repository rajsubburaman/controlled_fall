//
// Created by rajesh on 27/01/17.
//

#include "Robot_Model.h"
#include <fstream>
#include <iostream>
#include <sstream>
#include<math.h>
#include<Eigen/SVD>
#include <string>

# define PI 3.14159265358979323846

template<typename _Matrix_Type_>
_Matrix_Type_ pseudoInverse(const _Matrix_Type_ &a, double epsilon =
std::numeric_limits<double>::epsilon())
{
    Eigen::JacobiSVD< _Matrix_Type_ > svd(a ,Eigen::ComputeThinU |
                                             Eigen::ComputeThinV);
    double tolerance = epsilon * std::max(a.cols(), a.rows())
                       *svd.singularValues().array().abs()(0);
    return svd.matrixV() *  (svd.singularValues().array().abs() >
                             tolerance).select(svd.singularValues().array().inverse(),
                                               0).matrix().asDiagonal() * svd.matrixU().adjoint();
}

Robot_Model::Robot_Model(Model &model0,const VectorXd &q0, const VectorXd &qd0)
{
    Robot1 = model0;
    qdd_ref = VectorXd::Zero(q0.size());
    q_ref = q0;
    qd_ref = qd0;
    std::cout<<"My model dof:"<<Robot1.dof_count<<std::endl;
    UpdateKinematicsCustom(Robot1,&q_ref,&qd_ref,&qdd_ref);

}

Robot_Model::~Robot_Model()
{

}

void Robot_Model::GetLimits(const char *filename, VectorXd &Ll, VectorXd &Ul)
{
    std::ifstream infile(filename);
    std::string line;
    unsigned int i=0;
    while ((std::getline(infile, line)))
    {
        std::istringstream iss(line);
        double a, b;
        if (!(iss >> a >> b)) { break; } // error
        Ll[i]=a;Ul[i]=b;

        i++;
    }
    j_Ulimit = VectorXd::Zero(Ll.size());
    j_Llimit = VectorXd::Zero(Ll.size());
    j_Ulimit = Ul;
    j_Llimit = Ll;
}

void Robot_Model::jnt_lmtCheck(VectorXd &_qVal)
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

void Robot_Model::eucl_distance(const Vector3d &V1, const Vector3d &V2, double &dist)
{
    Vector3d tempV(0.0,0.0,0.0);
    tempV = V1-V2;
    dist = sqrt(pow(tempV(0),2) + pow(tempV(1),2) + pow(tempV(2),2));
}

int Robot_Model::Sign(const double &x)
{
    if (x >= 0) return 1;
    if (x < 0) return -1;
    return 0;
}

void Robot_Model::construct_plane(const Vector3d &p1, const Vector3d &p2, const Vector3d &p3, Vector4d &coeff_vec)
{
    Vector3d normV(0.0,0.0,0.0);
    normV = ((p3-p1).cross(p2-p1));
    coeff_vec.segment(0,3) = normV;
    coeff_vec(3) = -1*(normV.dot(p1));

    std::cout<<"Plane coeff: "<<std::endl;
    std::cout<<coeff_vec.transpose()<<std::endl;
}

double Robot_Model::plane_dist(const Vector4d &_plane_coeff, const Vector3d &_pt)
{
    Vector3d coeff_vec(_plane_coeff(0),_plane_coeff(1),_plane_coeff(2));
    return((_pt.dot(coeff_vec)) + _plane_coeff(3));
}

void Robot_Model::plane_proj_pt(const Vector4d &_coeff_vec, const Vector3d &ini_pos, Vector3d &proj_pos)
{
    double D = 0;
    double a,b,c,d,e,f;
    a = _coeff_vec(0); b = _coeff_vec(1); c = _coeff_vec(2);
    d = ini_pos(0); e = ini_pos(1); f = ini_pos(2);
    D = -((a*d) + (b*e) + (c*f) + _coeff_vec(3))/(sqrt(a)+sqrt(b)+sqrt(c));

    proj_pos(0) = proj_pos(0) + D*ini_pos(0);
    proj_pos(1) = proj_pos(1) + D*ini_pos(1);
    proj_pos(2) = proj_pos(2) + D*ini_pos(2);

    std::cout<<"projected point on plane: "<<proj_pos.transpose()<<std::endl;
}

void Robot_Model::Planar_angleWN(const Vector3d &v1, const Vector3d &v2, const unsigned int &plane, double &Angle)
{
    Vector3d V1,V2;
    V1 = v1; V2 = v2;
    //if(!(plane==0))
    //{
        V1(plane)=0;
        V2(plane)=0;
    //}

    Angle = atan2((V1.cross(V2)).norm(),V1.dot(V2));
    Angle = (180/PI)*Angle;
}

void Robot_Model::Planar_angle(const Vector3d &v1, const Vector3d &v2, const Vector3d &vn,
                               const unsigned int &plane, double &Angle)
{
    Vector3d V1(0.0,0.0,0.0), V2(0.0,0.0,0.0);
    V1 = v1; V2 = v2;
    //if(!(plane==0))
    //{
        V1(plane)=0;
        V2(plane)=0;
    //}
    int sgn;
    Angle = atan2((V1.cross(V2)).norm(),V1.dot(V2));
    //Angle = (180/PI)*Angle;
    sgn = Sign(vn.dot(V1.cross(V2)));
    Angle = sgn*Angle;  
}

void Robot_Model::BodySpatialJacobian_Base(Model &model,const Math::VectorNd &Q, unsigned int body_id,
                                           Math::MatrixNd &G, bool update_kinematics)
{
    // Update the Kinematics if necessary
    if (update_kinematics) {
        UpdateKinematicsCustom (model, &Q, NULL, NULL);
    }

    assert (G.rows() == 6 && G.cols() == model.qdot_size );

    unsigned int reference_body_id = body_id;
    RigidBodyDynamics::Math::SpatialTransform base_to_body;

    if (model.IsFixedBodyId(body_id)) {
        unsigned int fbody_id = body_id - model.fixed_body_discriminator;
        reference_body_id = model.mFixedBodies[fbody_id].mMovableParent;
        base_to_body = model.mFixedBodies[fbody_id].mParentTransform * model.X_base[reference_body_id];
    } else {
        base_to_body = model.X_base[reference_body_id];
    }

    unsigned int j = reference_body_id;

    while (j != 0) {
        unsigned int q_index = model.mJoints[j].q_index;

        if (model.mJoints[j].mDoFCount == 3) {
            G.block(0,q_index,6,3) = (model.X_base[j].inverse()).toMatrix() * model.multdof3_S[j];
        } else {
            G.block(0,q_index,6,1) = model.X_base[j].inverse().apply(model.S[j]);
        }

        j = model.lambda[j];
    }
}

std::vector<unsigned int> Robot_Model::Extract_indices(const VectorXd &Ang_vec, const double &cutoff, const char *RelOp)
{
    Matrix<bool,Dynamic,1> result;
    std::ptrdiff_t k=0;
    if(RelOp=="geq")
    {
        result = ((Ang_vec.array().abs())>=cutoff);
    }
    else if(RelOp=="leq")
    {
        result = ((Ang_vec.array())<=cutoff);
    }
    else
    {
        result = ((Ang_vec.array())==cutoff);
    }

    double res2=1;
    std::vector<unsigned int>indices;
    while(res2==1)
    {
        res2 = (result.array()).maxCoeff(&k);
        result(k)=0;
        if(res2==1)
        {
            indices.push_back(k);
        }

    }
    return(indices);
}

MatrixXd Robot_Model::act_joint_sel()
{
    MatrixXd Zeros, Iden1, Smat;
    Zeros = MatrixXd::Zero(Robot1.dof_count-6,6);
    Iden1 = MatrixXd::Identity(Robot1.dof_count-6,Robot1.dof_count-6);
    Smat = MatrixXd::Zero(Robot1.dof_count-6,Robot1.dof_count);
    Smat.block(0,0,Robot1.dof_count-6,6) = Zeros;
    Smat.block(0,6,Robot1.dof_count-6,Robot1.dof_count-6) = Iden1;

    return(Smat);
}

void Robot_Model::Get_COG_Jacobian(const VectorXd &q0, MatrixXd &_G)
{
    VectorXd qd0 = VectorXd::Zero(q0.size());
    VectorXd tempV = VectorXd::Zero(q0.size());
    UpdateKinematicsCustom(Robot1,&q0,&qd0,NULL);
    unsigned int nBody = Robot1.mBodies.size();
    _G = MatrixXd::Zero(3,Robot1.dof_count);
    MatrixXd tempG = MatrixXd::Zero(3,Robot1.dof_count);
    double mass = 0.0;
    double tot_mass = 0.0;
    Vector3d relPos(0.0,0.0,0.0);
    for(unsigned int i=2;i<nBody;i++)
    {
        //std::cout<<"Body name: "<<Robot1.GetBodyName(i)<<std::endl;
        mass = Robot1.mBodies[i].mMass;
        tempG.setZero(3,Robot1.dof_count);
        relPos = Robot1.mBodies[i].mCenterOfMass;
        CalcPointJacobian(Robot1,q0,i,relPos,tempG,true);
        _G = _G + (mass*tempG);
        tot_mass = mass + tot_mass;
    }
    //std::cout<<"Jacobian CoG(before dividing):"<<std::endl;
    //std::cout<<_G<<std::endl;
    _G = _G/tot_mass;
    //std::cout<<"total mass: "<<tot_mass<<std::endl;
    //std::cout<<"Jacobian CoG(after dividing):"<<std::endl;
    //std::cout<<_G<<std::endl;
}

void Robot_Model::Get_NullSpace(const VectorXd &q0, const std::vector<unsigned int> &_fxd_body_ID,
                                const std::vector<unsigned int> &_torso_Ort_ind, const bool &CoG_ctrl,
                                MatrixXd &_null_space)
{
    VectorXd qd0;
    qd0 = VectorXd::Zero(q0.size());

    std::vector<unsigned int> fbody_ID;
    for(unsigned int i=0; i<_fxd_body_ID.size(); i++)
    {
        fbody_ID.push_back(_fxd_body_ID[i]);
    }
    //if(_torso_Ort_ind.size()>0)
    fbody_ID.push_back(Robot1.GetBodyId("torso"));

    Vector3d relPos(0.0,0.0,0.0);
    unsigned int CG_ctrl;
    if(CoG_ctrl)
        CG_ctrl = 3;
    else
        CG_ctrl = 0;
    UpdateKinematicsCustom(Robot1,&q0,&qd0,NULL);

    unsigned int nID = fbody_ID.size();
    MatrixXd temp_pGF = MatrixXd::Zero(6*(nID-1)+_torso_Ort_ind.size()+CG_ctrl,Robot1.dof_count);

    MatrixXd tempG = MatrixXd::Zero(6,Robot1.dof_count);
    MatrixXd _Jc, _pJc;
    _Jc = MatrixXd::Zero(6*(nID-1)+_torso_Ort_ind.size()+CG_ctrl,Robot1.dof_count);

    for(unsigned int i=0;i<nID;i++)
    {
        tempG = MatrixXd::Zero(6,Robot1.dof_count);
        CalcPointJacobian6D(Robot1,q0,fbody_ID[i],relPos,tempG,true);
        if(i<nID-1)
        {
            temp_pGF.block(i*6,0,6,Robot1.dof_count) = tempG;
        }
        else
        {
            if(_torso_Ort_ind.size()==3)
            {
                temp_pGF.block(i*6,0,3,Robot1.dof_count) = tempG.block(0,0,3,Robot1.dof_count);
            }
            else
            {
                for(unsigned int j=0;j<_torso_Ort_ind.size();j++)
                {
                    temp_pGF.block((i*6)+j,0,1,Robot1.dof_count) = tempG.block(_torso_Ort_ind[j],0,1,Robot1.dof_count);
                }
            }
            //temp_pGF.block(i*6,0,1,Robot1.dof_count) = tempG.block(0,0,1,Robot1.dof_count);
            //temp_pGF.block(i*6+1,0,1,Robot1.dof_count) = tempG.block(2,0,1,Robot1.dof_count);
        }
        tempG = MatrixXd::Zero(6,Robot1.dof_count);
    }

    if(CoG_ctrl)
    {
        tempG = MatrixXd::Zero(3,Robot1.dof_count);
        Get_COG_Jacobian(q0,tempG);
        temp_pGF.block(6*(nID-1)+_torso_Ort_ind.size(),0,CG_ctrl,Robot1.dof_count) = tempG.block(0,0,CG_ctrl,Robot1.dof_count);
        _Jc = temp_pGF;
        _pJc = pseudoInverse(temp_pGF);
    }
    else
    {
        _Jc = temp_pGF;
        _pJc = pseudoInverse(temp_pGF);
    }

    MatrixXd Iden;
    Iden = MatrixXd::Identity(q0.size(),q0.size());
    _null_space = MatrixXd::Identity(q0.size(),q0.size());
    _null_space = Iden - _pJc*_Jc;
}

void Robot_Model::Get_Jacob_NullSpace(const VectorXd &_q0, const MatrixXd &_Jns, MatrixXd &_Ns)
{
    MatrixXd Iden, _pJns;
    Iden = MatrixXd::Identity(_q0.size(),_q0.size());
    _Ns = MatrixXd::Identity(_q0.size(),_q0.size());
    _pJns = MatrixXd::Zero(_Jns.cols(),_Jns.rows()); 
    _pJns = Get_pseudoInverse(_Jns);
    _Ns = Iden - _pJns*_Jns;
}

void Robot_Model::Get_pseudo_footCOG(const std::vector<unsigned int> &Ort_ind, const VectorXd &q0, MatrixXd &_Jc, MatrixXd &_pGF)
{
    std::cout<<"/*************************************** Enters pseudo footCoG *************************************/"<<std::endl;
    std::cout<<"q0 size: "<<q0.size()<<std::endl;
    std::cout<<q0.transpose()<<std::endl;
    std::cout<<Robot1.dof_count<<std::endl;
    VectorXd qd0;
    qd0 = VectorXd::Zero(q0.size());
    std::vector<unsigned int> fbody_id;
    fbody_id.push_back(Robot1.GetBodyId("l_sole"));
    fbody_id.push_back(Robot1.GetBodyId("r_sole"));
    fbody_id.push_back(Robot1.GetBodyId("torso"));
    Vector3d relPos(0.0,0.0,0.0);
    Vector3d lknee(0.0,0.0,0.0), rknee(0.0,0.0,0.0);
    lknee = CalcBodyToBaseCoordinates(Robot1,q0,Robot1.GetBodyId("LLowLeg"),relPos,true);
    rknee = CalcBodyToBaseCoordinates(Robot1,q0,Robot1.GetBodyId("RLowLeg"),relPos,true);
    unsigned int CG_ctrl;
    unsigned int sInd;
    if((lknee(2)<=0.15)||(rknee(2)<=0.15))
    {
        CG_ctrl = 3;
        sInd = 0;
    } else
    {
        CG_ctrl = 3;
        sInd = 0;
    }

    //std::cout<<"torso id: "<<Robot1.GetBodyId("torso")<<std::endl;
    //std::cout<<"body name: "<<Robot1.GetBodyName(fbody_id[2])<<std::endl;
    //std::cout<<"torso position: "<<CalcBodyToBaseCoordinates(Robot1,q0,fbody_id[2],relPos,true).transpose()<<std::endl;
    UpdateKinematicsCustom(Robot1,&q0,&qd0,NULL);

    unsigned int nID = fbody_id.size();
    MatrixXd temp_pGF = MatrixXd::Zero(6*(nID-1)+Ort_ind.size()+CG_ctrl,Robot1.dof_count);
    MatrixXd tempG = MatrixXd::Zero(6,Robot1.dof_count);
    _Jc = MatrixXd::Zero(6*(nID-1)+Ort_ind.size()+CG_ctrl,Robot1.dof_count);

    for(unsigned int i=0;i<nID;i++)
    {
        tempG = MatrixXd::Zero(6,Robot1.dof_count);
        CalcPointJacobian6D(Robot1,q0,fbody_id[i],relPos,tempG,true);
        if(i<nID-1)
        {
            temp_pGF.block(i*6,0,6,Robot1.dof_count) = tempG;
        }
        else
        {
            if(Ort_ind.size()==3)
            {
                temp_pGF.block(i*6,0,3,Robot1.dof_count) = tempG.block(0,0,3,Robot1.dof_count);
            }
            else
            {
                for(unsigned int j=0;j<Ort_ind.size();j++)
                {
                    temp_pGF.block((i*6)+j,0,1,Robot1.dof_count) = tempG.block(Ort_ind[j],0,1,Robot1.dof_count);
                }
            }
            //temp_pGF.block(i*6,0,1,Robot1.dof_count) = tempG.block(0,0,1,Robot1.dof_count);
            //temp_pGF.block(i*6+1,0,1,Robot1.dof_count) = tempG.block(2,0,1,Robot1.dof_count);
        }
        tempG = MatrixXd::Zero(6,Robot1.dof_count);
    }

    tempG = MatrixXd::Zero(3,Robot1.dof_count);
    Get_COG_Jacobian(q0,tempG);
    //CalcPointJacobian6D(Robot1,q0,Robot1.GetBodyId("Waist"),relPos,tempG,true);
    temp_pGF.block(6*(nID-1)+Ort_ind.size(),0,CG_ctrl,Robot1.dof_count) = tempG.block(sInd,0,CG_ctrl,Robot1.dof_count);
    _Jc = temp_pGF;
    _pGF = MatrixXd::Zero(_Jc.cols(),_Jc.rows());
    _pGF = pseudoInverse(temp_pGF);
}

void Robot_Model::Get_hand_cpts(const char *h_name, std::vector<unsigned int> &h_cpts)
{
    h_cpts.clear();
    std::string _h_name = h_name;
    unsigned int size_of_Hcon;
    std::string lhand_cpts[] = {"LSoftHand", "LElb", "LShr"};
    std::string rhand_cpts[] = {"RSoftHand", "RElb", "RShr"};

    size_of_Hcon = sizeof(lhand_cpts)/ sizeof(lhand_cpts[0]);

    if(_h_name=="LSoftHand")
    {
      for(unsigned int i=0; i<size_of_Hcon; i++)
      {
          h_cpts.push_back(Robot1.GetBodyId(lhand_cpts[i].c_str()));
      }
    }
    else if(_h_name=="RSoftHand")
    {
        for(unsigned int i=0; i<size_of_Hcon; i++)
        {
            h_cpts.push_back(Robot1.GetBodyId(rhand_cpts[i].c_str()));
        }
    }
    else
    {
        std::cout<<"Choose either left or right hand !!!"<<std::endl;
    }
}

void Robot_Model::Get_hand_crad(const VectorXd &_q0, std::vector<double> &_h_crad)
{
    _h_crad.clear();
    unsigned int size_of_Hcon;
    double elb_dist,shldr_dist,hand_dist;
    std::string lhand_cpts[] = {"LSoftHand", "LElb", "LShr"};
    std::string rhand_cpts[] = {"RSoftHand", "RElb", "RShr"};
    Vector3d waist_pos(0.0,0.0,0.0), shldr_pos(0.0,0.0,0.0), elb_pos(0.0,0.0,0.0),
             hand_pos(0.0,0.0,0.0), loc_pos(0.0,0.0,0.0);

    size_of_Hcon = sizeof(lhand_cpts)/ sizeof(lhand_cpts[0]);
    waist_pos = CalcBodyToBaseCoordinates(Robot1,_q0,Robot1.GetBodyId("Waist"),loc_pos,true);
    hand_pos = CalcBodyToBaseCoordinates(Robot1,_q0,Robot1.GetBodyId("LSoftHand"),loc_pos,true);
    elb_pos = CalcBodyToBaseCoordinates(Robot1,_q0,Robot1.GetBodyId("LElb"),loc_pos,true);
    shldr_pos = CalcBodyToBaseCoordinates(Robot1,_q0,Robot1.GetBodyId("LShr"),loc_pos,true);

    eucl_distance(waist_pos,shldr_pos,shldr_dist);
    eucl_distance(shldr_pos,elb_pos,elb_dist);
    elb_dist = (shldr_dist + (0.85*elb_dist));

    eucl_distance(shldr_pos,hand_pos,hand_dist);
    hand_dist = (shldr_dist+(0.85*hand_dist));

    _h_crad.push_back(hand_dist);
    _h_crad.push_back(elb_dist);
    _h_crad.push_back(shldr_dist);
}

void Robot_Model::Get_body_cpts(std::vector<unsigned int> &b_cpts)
{
    unsigned int size_of_Bcon;
    std::string body_cpts[] = {"base_ctrl1", "bk_ctrl1" };

    size_of_Bcon = sizeof(body_cpts)/ sizeof(body_cpts[0]);
    std::cout<<"size of body cpts: "<<size_of_Bcon<<std::endl;
    for(unsigned int i=0; i<size_of_Bcon; i++)
    {
        b_cpts.push_back(Robot1.GetBodyId(body_cpts[i].c_str()));
    }
}

void Robot_Model::compute_capPoint(const Vector3d &CoG_vel, const double &rob_ht, Vector3d &cap_point)
{
    cap_point.setZero(3);
    cap_point = CoG_vel*(sqrt(rob_ht/-Robot1.gravity(2)));
}

void Robot_Model::GetTau(const VectorXd &q0, const VectorXd &qd0, const VectorXd &qdd0,
                         const std::vector<unsigned int>&_bodyID, VectorXd &tau0)
{
    VectorXd tempTau = VectorXd::Zero(Robot1.dof_count);
    //std::cout<<"Enters the model:"<<std::endl;
    Vector3d relPos(0.0,0.0,0.0);
    //unsigned int bodyID = Robot1.GetBodyId("base_link");
    //std::cout<<"BodyID:"<<" "<<bodyID<<std::endl;
    MatrixXd G = MatrixXd::Zero(6,Robot1.dof_count);
    MatrixXd Gf = MatrixXd::Zero(_bodyID.size()*6,Robot1.dof_count);
    InverseDynamics(Robot1,q0,qd0,qdd0,tempTau,NULL);
    //std::cout<<"Enters the model:"<<" "<<tempTau.size()<<std::endl;
    for(unsigned int ii=0;ii<_bodyID.size();ii++)
    {
        //std::cout<<"Projection point: "<<ii<<std::endl;
        //std::cout<<Robot1.GetBodyName(_bodyID[ii])<<std::endl;
        //std::cout<<(CalcBodyToBaseCoordinates(Robot1,q0,_bodyID[ii],relPos,true)).transpose()<<std::endl;
        G.setZero(6,Robot1.dof_count);
        CalcBodySpatialJacobian(Robot1,q0,_bodyID[ii],G,true);
        //BodySpatialJacobian_Base(Robot1,q0,_bodyID[ii],G,true);
        Gf.block(ii*6,0,6,Robot1.dof_count)=G;
    }
    std::cout<<"Gf size:"<<" "<<Gf.rows()<<"x"<<Gf.cols()<<std::endl;
    MatrixXd Iden = MatrixXd::Identity(Robot1.dof_count,Robot1.dof_count);
    MatrixXd Nc = MatrixXd::Zero(Robot1.dof_count,Robot1.dof_count);
    MatrixXd pinvGf = MatrixXd::Zero(Gf.cols(),Gf.rows());
    pinvGf = pseudoInverse(Gf);
    Nc = Iden-(pinvGf*Gf);
    MatrixXd temp = Nc.block(6,6,Robot1.dof_count-6,Robot1.dof_count-6);
    MatrixXd temp1 = Nc.block(6,0,Robot1.dof_count-6,Robot1.dof_count);
    MatrixXd temp2 = MatrixXd::Zero(temp.cols(),temp.rows());
    temp2 = pseudoInverse(temp);
    MatrixXd projector = temp2*temp1;
    //MatrixXd projector = pseudoInverse(Nc.block(6,6,2,2))*Nc.block(6,0,2,8);
    tau0 = projector*tempTau;
    //std::cout<<"tau0 size:"<<" "<<tau0.rows()<<"x"<<tau0.cols()<<std::endl;
    //std::cout<<"tau0 values:"<<" "<<tau0.transpose()<<std::endl;
}

void Robot_Model::Get_COG(const VectorXd &q0, const VectorXd &qd0, double &_tot_mass, Vector3d &_CoM)
{
    UpdateKinematicsCustom(Robot1,&q0,&qd0,NULL);
    unsigned int nBody = Robot1.mBodies.size();
    unsigned int floatingDOF = 6;
    Vector3d temp_CoG(0.0,0.0,0.0);
    VectorXd link_mass = VectorXd::Zero(nBody-6);
    MatrixXd link_mCoG = MatrixXd::Zero(nBody-6,3);
    MatrixXd link_CoG = MatrixXd::Zero(nBody-6,3);

    double mass;
    Math::Vector3d CoM(0.0,0.0,0.0);
    RigidBodyDynamics::Utils::CalcCenterOfMass(Robot1,q0,qd0,mass,CoM,NULL,NULL,true);

    _CoM = CoM;
    _tot_mass = mass;
}

void Robot_Model::Get_RPY(const Matrix3d &Ort_Mat, Vector3d &eul_ang)
{
    tfScalar r,p,y;
    tf::Matrix3x3 tfOrt;
    tfOrt.setValue(Ort_Mat(0,0),Ort_Mat(1,0),Ort_Mat(2,0),
                   Ort_Mat(0,1),Ort_Mat(1,1),Ort_Mat(2,1),
                   Ort_Mat(0,2),Ort_Mat(1,2),Ort_Mat(2,2));
    tf::Matrix3x3(tfOrt).getRPY(r,p,y,1);
    eul_ang.setZero(3);
    eul_ang(0) = r; eul_ang(1) = p; eul_ang(2) = y;
}

void Robot_Model::Get_Quat(const Matrix3d &Ort_Mat, Vector4d &quat_val)
{
    tf::Matrix3x3 tfOrt;
    tfOrt.setValue(Ort_Mat(0,0),Ort_Mat(1,0),Ort_Mat(2,0),
                   Ort_Mat(0,1),Ort_Mat(1,1),Ort_Mat(2,1),
                   Ort_Mat(0,2),Ort_Mat(1,2),Ort_Mat(2,2));
    tf::Quaternion ortQt;
    tf::Matrix3x3(tfOrt).getRotation(ortQt);
    quat_val(0) = ortQt.getW();
    quat_val(1) = ortQt.getX();
    quat_val(2) = ortQt.getY();
    quat_val(3) = ortQt.getZ();
}

void Robot_Model::Quat_Eul(const Vector4d &Quat, Vector3d &Eul)
{
    double heading, attitude, bank;

    double x = Quat[0];
    double y = Quat[1];
    double z = Quat[2];
    double w = Quat[3];

    double sqx = std::pow(x,2.0);
    double sqy = std::pow(y,2.0);
    double sqz = std::pow(z,2.0);
    double sqw = std::pow(w,2.0);

    double unitN = Quat.norm();
    double test =  (x*y)+(z*w);

    if(test > 0.499*unitN)
    {
        heading = 2 * atan2(x,w);
        attitude = M_PI/2;
        bank = 0;
        Eul << bank,heading,attitude;
        return;
    }

    if(test < -0.499*unitN)
    {
        heading = -2 * atan2(x,w);
        attitude = -M_PI/2;
        bank = 0;
        Eul << bank,heading,attitude;
        return;
    }

    heading = atan2((2*y*w)-(2*x*z) , sqx - sqy - sqz + sqw);
    attitude = asin(2*test/unitN);
    bank = atan2((2*x*w)-(2*y*z) , -sqx + sqy - sqz + sqw);

    Eul << bank,heading,attitude;
}

void Robot_Model::Axis_ang_Mat(const Vector3d &_axisV, const double &_angle, Matrix3d &_ortMat)
{
    //std::cout << "Axis: " << _axisV.transpose() << std::endl;
    //std::cout << "Angle: " << _angle << std::endl;
  //if(std::abs(_angle)>0){
    tfScalar ang = _angle;
    tf::Vector3 axis;
    axis = tf::Vector3(_axisV[0], _axisV[1], _axisV[2]);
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
   // std::cout << "desired rotation matrix X:" << std::endl;
   // std::cout << des_RotMat << std::endl;
    _ortMat = Matrix3d::Identity();
    _ortMat = des_RotMat;
  /*}
  else
  {
    _ortMat = Matrix3d::Identity();
  }*/
}

void Robot_Model::Get_Ort_err(const Matrix3d &_cur_Ort, const Matrix3d &_des_Ort, Vector3d &_ort_err)
{
    _ort_err.setZero(3);
    _ort_err = 0.5*((_cur_Ort.col(0).cross(_des_Ort.col(0))) + (_cur_Ort.col(1).cross(_des_Ort.col(1))) +
                      (_cur_Ort.col(2).cross(_des_Ort.col(2))));
}

void Robot_Model::Get_COG_Velocity(const VectorXd &q0, const VectorXd &qd0, Vector3d &_cogVel)
{
    unsigned int nBody = Robot1.mBodies.size();
    _cogVel.setZero(3);
    Vector3d gazVel(0.0,0.0,0.0);
    Math::Vector3d tempVel(0.0,0.0,0.0);
    Math::Vector3d tempCoG_Vel(0.0,0.0,0.0);
    double tot_mass = 0.0;
    Vector3d relPos(0.0,0.0,0.0);
    RigidBodyDynamics::Utils::CalcCenterOfMass(Robot1,q0,qd0,tot_mass,tempVel,&tempCoG_Vel,NULL,true);
    _cogVel = tempCoG_Vel;
}

void Robot_Model::Get_Quat_AngVel(const Vector4d &_quat_dt, const Vector4d &_quat_t, const double &_dt,
		                  Vector3d &_ang_Vel)
{
   Vector4d quat_rate(0.0,0.0,0.0,0.0);
   Vector3d tempV(0.0,0.0,0.0);
    quat_rate = (_quat_t - _quat_dt)/_dt;
    MatrixXd t_mat;
    t_mat = MatrixXd::Zero(3,4);
    
    /*t_mat << -1*_quat_t(1), _quat_t(0), _quat_t(3), -1*_quat_t(2),
            -1*_quat_t(2), -1*_quat_t(3), _quat_t(0), _quat_t(1),
            -1*_quat_t(3), _quat_t(2), -1*_quat_t(1), _quat_t(0);*/
    t_mat << -1*_quat_t(1), _quat_t(0), -1*_quat_t(3), _quat_t(2),
            -1*_quat_t(2), _quat_t(3), _quat_t(0), -1*_quat_t(1),
            -1*_quat_t(3), -1*_quat_t(2), _quat_t(1), _quat_t(0);	    
   
    tempV = t_mat*quat_rate;
    std::cout<<"Enters here!!!"<<std::endl;
   _ang_Vel = -2*tempV;
   std::cout<<"Enters here!!!"<<std::endl;
    std::cout<<"desired ort angVel: "<<_ang_Vel.transpose()<<std::endl;
}

MatrixXd Robot_Model::Get_pseudoInverse(const MatrixXd &Jmat)
{
    MatrixXd pJmat;
    pJmat = MatrixXd::Zero(Jmat.cols(),Jmat.rows());
    pJmat = Jmat.transpose()*((Jmat*Jmat.transpose()).inverse());
    //pJmat = pseudoInverse(Jmat);
    return(pJmat);
}

Matrix3d Robot_Model::Get_des_Orientation(const Matrix3d &cur_Ort, const Vector3d &rpy)
{
    Matrix3d int_Ort , des_Ort;
    int_Ort.setZero();
    des_Ort.setZero();

    tf::Matrix3x3 tfOrt_int;
    tfOrt_int.setIdentity();

    tfOrt_int.setRPY(rpy(0),rpy(1),rpy(2));

    std::vector<tf::Vector3> tempCol;

    tempCol.push_back(tfOrt_int.getColumn(0));
    tempCol.push_back(tfOrt_int.getColumn(1));
    tempCol.push_back(tfOrt_int.getColumn(2));

    for(unsigned int j=0;j<3;j++)
    {
        int_Ort(0,j) = tempCol[j].x();
        int_Ort(1,j) = tempCol[j].y();
        int_Ort(2,j) = tempCol[j].z();
    }
    des_Ort = int_Ort*cur_Ort;
    return(des_Ort);
}

void Robot_Model::Plane_dist(const MatrixXd &_p1, const MatrixXd &_p2, const Vector3d &pt, double &pdist, Vector3d &Proj_pt)
{
    Vector3d p1(0.0,0.0,0.0),p2(0.0,0.0,0.0);
    Vector3d p3(0.0,0.0,0.0);
    p1 = _p1.row(0); p2 = _p2.row(0);
    p3 = (p1+p2)/2;
    p3(2) = 1.0;
    Vector3d nvec(0.0,0.0,0.0);
    Vector3d p2p1,p3p1;
    p2p1 = p1-p2;
    p3p1 = p1-p3;
    nvec = p2p1.cross(p3p1);
    nvec = nvec/nvec.norm();
    double pl_cnst = nvec.dot(p1);
    pdist = (nvec.dot(pt))-pl_cnst;
    Proj_pt = pt-(pdist*nvec);
}

MatrixXd Robot_Model::Get_SupPolygon(const VectorXd &_q0, const char *_supPolyg_type)
{
   std::string inner_Fname[] = {"l_foot_upper_right_link","r_foot_upper_left_link","r_foot_lower_left_link","l_foot_lower_right_link"};
   std::string outer_Fname[] = {"l_foot_upper_left_link","r_foot_upper_right_link","r_foot_lower_right_link","l_foot_lower_left_link"};
   unsigned int size_of_Fcon;
   std::string Polyg_type;
   Vector3d temp_Pos(0.0,0.0,0.0), relPos(0.0,0.0,0.0);
   MatrixXd sup_Polyg;
   size_of_Fcon = sizeof(inner_Fname)/ sizeof(inner_Fname[0]);
   sup_Polyg = MatrixXd::Zero(4,3);
   Polyg_type = _supPolyg_type;
    if(Polyg_type=="inner")
    {
      for(unsigned int i=0; i<size_of_Fcon;i++)
      {
          temp_Pos = CalcBodyToBaseCoordinates(Robot1,_q0,Robot1.GetBodyId(inner_Fname[i].c_str()),relPos,true);
          sup_Polyg.row(i) = temp_Pos;
      }
    }
    else
    {
        for(unsigned int i=0; i<size_of_Fcon;i++)
        {
            temp_Pos = CalcBodyToBaseCoordinates(Robot1,_q0,Robot1.GetBodyId(outer_Fname[i].c_str()),relPos,true);
            sup_Polyg.row(i) = temp_Pos;
        }
    }
    return (sup_Polyg);
}


bool Robot_Model::supPolyg_filter(const MatrixXd &rob_supPolyg, const Vector3d &query_pt)
{
    double pl_dist = 0.0;
    Vector3d proj_pt(0.0,0.0,0.0);
    double x_max, x_min, y_max, y_min;
    x_max = rob_supPolyg.col(0).maxCoeff(); x_min = rob_supPolyg.col(0).minCoeff();
    y_max = rob_supPolyg.col(1).maxCoeff(); y_min = rob_supPolyg.col(1).minCoeff();

    if((query_pt(0)<=x_max)&&(query_pt(0)>x_min))
    {
        if((query_pt(1)<=y_max)&&(query_pt(1)>y_min))
        {
            std::cout<<"Queried point is inside the support polygon !!"<<std::endl;
            pl_dist = 0.0;
        } else
        {
            std::cout<<"Queried point is outside the support polygon !!"<<std::endl;
            pl_dist = 1.0;
        }
    }
// Need to check the following commented code
   /* for (unsigned int i=0;i<rob_supPolyg.rows()-1;i++)
    {
        Plane_dist(rob_supPolyg.row(i),rob_supPolyg.row(i+1),query_pt,pl_dist,proj_pt);
//        std::cout<<"Plane distance: "<<pl_dist<<std::endl;
        if(pl_dist>0.0)
        {
            std::cout<<"Plane distance: "<<pl_dist<<std::endl;
            std::cout<<"Queried point is outside the support polygon: "<<pl_dist<<std::endl;
            break;
        }
    }*/
    if(pl_dist>0.0)
        return(1);
    else
        return(0);
}
