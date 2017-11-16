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