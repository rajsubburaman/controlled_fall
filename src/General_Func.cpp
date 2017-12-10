//
// Created by rajesh on 15/11/17.
//
#include <General_Func.h>

void General_Func::read_ParamFile(const char *filename, std::vector<double> &_param_vec)
{
    std::string line;
    std::ifstream myfile (filename);
    _param_vec.clear();

    if (myfile.is_open())
    {
        while (getline(myfile, line))
        {
            std::istringstream iss(line);
            double a;
            if (!(iss >> a)) { break; } // error
            _param_vec.push_back(a);
        }
        myfile.close();
    }
}

void General_Func::read_File2Mat(const char *filename, MatrixXd &_param_Mat)
{
    std::string line;
    std::ifstream myfile (filename);
    std::vector<double> _param_vec;
    _param_vec.clear();

    if (myfile.is_open())
    {
        while (getline(myfile, line))
        {
            std::istringstream iss(line);
            double a;
            if (!(iss >> a)) { break; } // error
            _param_vec.push_back(a);
        }
        myfile.close();
    }

    MatrixXd tempMat;
    tempMat = MatrixXd::Zero(_param_vec.size(),1);
    for(unsigned int k=0; k<_param_vec.size(); k++)
    {
        tempMat(k,0) = _param_vec[k];
    }
    tempMat.resize(_param_Mat.rows(),_param_Mat.cols());
    _param_Mat = tempMat;
    std::cout<<"Param matrix: "<<std::endl;
    std::cout<<_param_Mat<<std::endl;
}

void General_Func::start_block(const char *block_name)
{
    std::cout<<"/************************************************** "<<block_name<<" ***************************************/"<<std::endl;
}

void General_Func::end_block(const char *block_name)
{
    std::cout<<"/------------------------------------------------------"<<"End of "<<block_name<<"-----------------------------------------------------/"<<std::endl;

}

void General_Func::print_Vec(const char *filename, const VectorXd &vec)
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

void General_Func::readData_file(const char *filename, const unsigned int &dat_size, const char *VarName)
{

}

double General_Func::signVal(const double &val)
{
    if(val>0)
        return (1.0);
    else if(val<0)
        return (-1.0);
    else
        return(0.0);
}

Matrix3d General_Func::Get_rotMat(const double &_ang, const char *_axis)
{
    Matrix3d RMat;
    RMat = Matrix3d::Identity();

    std::string axis = _axis;

    if(axis=="X")
    {
       RMat << 1, 0, 0,
               0, cos(_ang), -sin(_ang),
               0, sin(_ang), cos(_ang);
    }
    else if(axis=="Y")
    {
        RMat << cos(_ang), 0, sin(_ang),
                0, 1, 0,
                -sin(_ang), 0, cos(_ang);
    }
    else if(axis=="Z")
    {
       RMat << cos(_ang), -sin(_ang), 0,
               sin(_ang), cos(_ang), 0,
               0, 0, 1;
    }
    else
    {
        std::cout<<"No valid axis chosen !!!"<<std::endl;
    }

    return(RMat);
}

double General_Func::Get_planarAngle(const Vector3d &_V1, const Vector3d &_V2, const Vector3d &_Vn, const double &_plane)
{
    double Angle = 0.0;
    Vector3d V1(0.0,0.0,0.0), V2(0.0,0.0,0.0), Vn(0.0,0.0,0.0);
    V1 = _V1; V2 = _V2;
    Vn = _Vn;
    if(!(_plane==0))
    {
        V1(_plane)=0;
        V2(_plane)=0;
    }
    int sgn;
    Angle = atan2((V1.cross(V2)).norm(),V1.dot(V2));
    //Angle = (180/PI)*Angle;
    sgn = signVal(Vn.dot(V1.cross(V2)));
    Angle = sgn*Angle;
    return (Angle);
}