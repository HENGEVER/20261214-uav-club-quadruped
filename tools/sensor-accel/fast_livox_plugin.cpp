#include <gazebo/physics/ode/ODEPhysics.hh>
#include <gazebo/physics/Link.hh>
#include <algorithm>
#include <array>
#include <limits>
namespace {
// Per-frame broad phase. The nearest intersection is still evaluated by Gazebo's ODE.
struct BVH {
 struct Item {dGeomID id; dReal b[6];};
 struct Node {dReal b[6];int a=-1,bchild=-1;dGeomID id=nullptr;};
 std::vector<Item> items;
 std::vector<Node> nodes;
 dGeomID ray;
 BVH(dSpaceID space,double length):ray(dCreateRay(nullptr,length)){
   dGeomRaySetParams(ray,0,0);dGeomRaySetClosestHit(ray,1);
   gather(space); nodes.reserve(2*items.size());
   if(!items.empty()) build(0,items.size());
 }
 ~BVH(){dGeomDestroy(ray);}
 void gather(dSpaceID sp){
   for(int i=0;i<dSpaceGetNumGeoms(sp);i++){
     auto o=dSpaceGetGeom(sp,i);
     if(!dGeomIsEnabled(o)) continue;
     if(dGeomIsSpace(o)){gather(reinterpret_cast<dSpaceID>(o));continue;}
     if(dGeomGetClass(o)==dRayClass) continue;
     if(!(dGeomGetCategoryBits(o)&~GZ_SENSOR_COLLIDE) && !(dGeomGetCollideBits(o)&GZ_SENSOR_COLLIDE))continue;
     Item item;item.id=o;dGeomGetAABB(o,item.b);items.push_back(item);
   }
 }
 int build(int l,int r){
   int k=nodes.size();nodes.emplace_back();Node &n=nodes[k];
   for(int a=0;a<6;a++)n.b[a]=items[l].b[a];
   for(int i=l+1;i<r;i++)for(int a=0;a<6;a+=2){
     n.b[a]=std::min(n.b[a],items[i].b[a]);
     n.b[a+1]=std::max(n.b[a+1],items[i].b[a+1]);
   }
   if(r-l==1){n.id=items[l].id;return k;}
   int a=0;for(int j:{2,4})if(n.b[j+1]-n.b[j]>n.b[a+1]-n.b[a])a=j;
   int m=(l+r)/2;
   std::nth_element(items.begin()+l,items.begin()+m,items.begin()+r,[a](const Item &x,const Item &y){
     return x.b[a]<y.b[a];});
   n.a=build(l,m);n.bchild=build(m,r);return k;
 }
 using Vec=ignition::math::Vector3d;
 double cast(const Vec &p,const Vec &v,double length){
   if(nodes.empty())return length;
   dGeomRaySet(ray,p.X(),p.Y(),p.Z(),v.X(),v.Y(),v.Z());
   double inv[3]={1./v.X(),1./v.Y(),1./v.Z()};
   int stack[64]={0};int top=1;double best=length;
   while(top){
     auto &n=nodes[stack[--top]];double a=0,b=best;
     for(int j=0;j<3;++j){
       double lo=(n.b[2*j]-p[j])*inv[j],hi=(n.b[2*j+1]-p[j])*inv[j];
       if(inv[j]<0)std::swap(lo,hi);
       a=std::max(a,lo);b=std::min(b,hi);
     }
     if(a>b)continue;
     if(!n.id){stack[top++]=n.a;stack[top++]=n.bchild;continue;}
     dContactGeom hit;
     if(dCollide(ray,n.id,1,&hit,sizeof(hit))>0 && hit.depth<best)best=hit.depth;
   }
   return best;
 }
};
}

//
// Created by lfc on 2021/2/28.
//

#include "livox_laser_simulation/livox_points_plugin.h"
#include <ros/ros.h>
#include <sensor_msgs/PointCloud.h>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/MultiRayShape.hh>
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/World.hh>
#include <gazebo/sensors/RaySensor.hh>
#include <gazebo/transport/Node.hh>
#include "livox_laser_simulation/csv_reader.hpp"
#include "livox_laser_simulation/livox_ode_multiray_shape.h"
#include <sdf/sdf_config.h>

namespace gazebo {

GZ_REGISTER_SENSOR_PLUGIN(LivoxPointsPlugin)

LivoxPointsPlugin::LivoxPointsPlugin() {}

LivoxPointsPlugin::~LivoxPointsPlugin() {}

void convertDataToRotateInfo(const std::vector<std::vector<double>> &datas, std::vector<AviaRotateInfo> &avia_infos) {
    avia_infos.reserve(datas.size());
    double deg_2_rad = M_PI / 180.0;
    for (auto &data : datas) {
        if (data.size() == 3) {
            avia_infos.emplace_back();
            avia_infos.back().time = data[0];
            avia_infos.back().azimuth = data[1] * deg_2_rad;
            avia_infos.back().zenith = data[2] * deg_2_rad - M_PI_2;  //转化成标准的右手系角度
        } else {
            ROS_INFO_STREAM("data size is not 3!");
        }
    }
}

void LivoxPointsPlugin::Load(gazebo::sensors::SensorPtr _parent, sdf::ElementPtr sdf) {
    std::vector<std::vector<double>> datas;
    // std::string file_name = sdf->Get<std::string>("csv_file_name");
    // ROS_INFO_STREAM("load csv file name:" << file_name);
    // if (!CsvReader::ReadCsvFile(file_name, datas)) {
    //     ROS_INFO_STREAM("cannot get csv file!" << file_name << "will return !");
    //     return;
    // }
    // 修改的版本
    std::string csv_file_name = sdf->Get<std::string>("csv_file_name");
    {
        ROS_INFO_STREAM("load csv file name:" << csv_file_name);
    }
    std::string resolved_csv_file_name = sdf::findFile(csv_file_name, true, true);
    if (resolved_csv_file_name.empty())
    {
        ROS_INFO_STREAM("cannot resolve csv file!" << csv_file_name << "will return !");
        return;
    }   
    if (!CsvReader::ReadCsvFile(resolved_csv_file_name, datas)) {
        ROS_INFO_STREAM("cannot get csv file!" << resolved_csv_file_name << "will return !");
        return;
    }


    
    sdfPtr = sdf;
    auto rayElem = sdfPtr->GetElement("ray");
    auto scanElem = rayElem->GetElement("scan");
    auto rangeElem = rayElem->GetElement("range");

    int argc = 0;
    char **argv = nullptr;
    auto curr_scan_topic = sdf->Get<std::string>("ros_topic");
    ROS_INFO_STREAM("ros topic name:" << curr_scan_topic);
    ros::init(argc, argv, curr_scan_topic);
    rosNode.reset(new ros::NodeHandle);
    rosPointPub = rosNode->advertise<sensor_msgs::PointCloud>(curr_scan_topic, 5);

    raySensor = _parent;
    auto sensor_pose = raySensor->Pose();
    SendRosTf(sensor_pose, raySensor->ParentName(), raySensor->Name());

    node = transport::NodePtr(new transport::Node());
    node->Init(raySensor->WorldName());
    scanPub = node->Advertise<msgs::LaserScanStamped>(_parent->Topic(), 50);
    aviaInfos.clear();
    convertDataToRotateInfo(datas, aviaInfos);
    ROS_INFO_STREAM("scan info size:" << aviaInfos.size());
    maxPointSize = aviaInfos.size();

    RayPlugin::Load(_parent, sdfPtr);
    laserMsg.mutable_scan()->set_frame(_parent->ParentName());
    // parentEntity = world->GetEntity(_parent->ParentName());
    parentEntity = this->world->EntityByName(_parent->ParentName());
    samplesStep=sdf->Get<int>("samples");
    downSample=std::max(1,sdf->Get<int>("downsample"));
    minDist=rangeElem->Get<double>("min");
    maxDist=rangeElem->Get<double>("max");
}
void LivoxPointsPlugin::OnNewLaserScans(){
    if (!parentEntity || !maxPointSize) return;
    auto ode=boost::dynamic_pointer_cast<physics::ODEPhysics>(world->Physics());
    sensor_msgs::PointCloud msg;
    msg.header.frame_id=raySensor->Name();
    msg.header.stamp=ros::Time::now();
    msg.points.reserve(samplesStep/downSample);
    {
      boost::recursive_mutex::scoped_lock lock(*ode->GetPhysicsUpdateMutex());
      // Gazebo 11.15.1: the upstream MultiRayShape reports [0,1000],
      // with ray origins translated by the SDF minimum. Verified against GetRange().
      constexpr double fullRange=1000.0;
      BVH tree(ode->GetSpaceId(),fullRange);
      auto pose=parentEntity->WorldPose()*raySensor->Pose();
      const auto end=currStartIndex+samplesStep;
      for(auto i=currStartIndex;i<end;i+=downSample){
        auto &a=aviaInfos[i%maxPointSize];
        ignition::math::Quaterniond q;
        q.Euler(ignition::math::Vector3d(0,a.zenith,a.azimuth));
        auto axis=q*ignition::math::Vector3d(1,0,0);
        auto dir=pose.Rot()*axis;
        double range=tree.cast(pose.Pos()+dir*minDist,dir,fullRange);
        if(range>=fullRange||range<=0)range=0;
        auto point=range*axis;
        msg.points.emplace_back();
        auto &out=msg.points.back();out.x=point.X();out.y=point.Y();out.z=point.Z();
      }
      currStartIndex=end%maxPointSize;
    }
    rosPointPub.publish(msg);
    ros::spinOnce();
}

void LivoxPointsPlugin::SendRosTf(const ignition::math::Pose3d&,const std::string&,const std::string&){}
}
