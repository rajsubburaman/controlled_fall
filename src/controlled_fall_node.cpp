#include "ros/ros.h"

#include <sstream>
#include <iostream>
#include <std_msgs/Float64.h>
#include <rbdl/rbdl_config.h>
#include <rbdl/rbdl.h>
#include <rbdl/Model.h>
#include <rbdl/addons/urdfreader/urdfreader.h>
#include <controlled_fall_mod.h>


using namespace RigidBodyDynamics;
using namespace Eigen;

RigidBodyDynamics::Model* _model = new RigidBodyDynamics::Model();
controlled_fall_mod *controlledFall_mod = NULL;

int main(int argc, char **argv)
{
 ros::init(argc, argv, "controlled_fall_node");
 if (!Addons::URDFReadFromFile ("/home/rajesh/catkin_ws/src/controlled_fall/bigman.urdf", _model, false))
    {
        std::cerr << "Error loading model ./bigman.urdf" << std::endl;
        abort();
    }

    controlledFall_mod = new controlled_fall_mod(*_model);
    controlledFall_mod->Init();

    ros::Rate rate(250);
    ros::Time last_time = ros::Time::now();

    while(ros::ok())
    {
      double begin_time, end_time;
        begin_time = ros::Time::now().toSec();
      //if((controlledFall_mod->count > 250)&&(controlledFall_mod->resCF==1))
      //{

          if(controlledFall_mod->readSim==true)
          {
              controlledFall_mod->Extract_data();
              controlledFall_mod->compute_qd();
              controlledFall_mod->pub_jntVal();
          }
        end_time = ros::Time::now().toSec();
        std::cout<<"computation time: "<<end_time - begin_time<<std::endl;
        controlledFall_mod->pub_control_state(end_time-begin_time);
      //}
      //  controlledFall_mod->count = controlledFall_mod->count + 1;
     ros::spinOnce();
     rate.sleep();
    }
    // %EndTag(SPIN)%
    return 0;
}
// %EndTag(FULLTEXT)%

