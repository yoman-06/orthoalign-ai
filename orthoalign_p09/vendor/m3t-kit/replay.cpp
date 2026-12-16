#include <m3t/region_modality.h>
#include <m3t/basic_depth_renderer.h>
#include <m3t/optimizer.h>
#include <opencv2/imgcodecs.hpp>
#include <iostream>
using namespace m3t;
using namespace std;
using T = Transform3fA;
void require(bool ok, const string& step) { if (!ok) throw runtime_error(step); }
T pose(cv::FileNode node) {
  T t=T::Identity();
  for(int i=0;i<16;++i) t.matrix()(i/4,i%4)=float(node[i]);
  return t;
}
class Still : public ColorCamera {
 public:
  Still(string name, cv::FileNode view):ColorCamera(name) {
    image_=cv::imread(string(view["image"]));
    auto k=view["k"];
    intrinsics_={float(k[0]),float(k[1]),float(k[2]),float(k[3]),image_.cols,image_.rows};
    set_camera2world_pose(pose(view["camera"]));
  }
  bool SetUp() override {return set_up_=!image_.empty();}
  bool UpdateImage(bool) override {return set_up_;}
};
struct Fragment {
  shared_ptr<Body> bone;
  vector<shared_ptr<Body>> jaws;
  T jaw_offset;
  vector<shared_ptr<RegionModality>> views;
  shared_ptr<Optimizer> optimizer;
};
int main(int argc,char**argv) try {
  require(argc==3,"replay config.json result.json");
  cv::FileStorage fs(argv[1],cv::FileStorage::READ);
  require(fs.isOpened(),"configuration");
  auto geo=make_shared<RendererGeometry>("bench");
  vector<Fragment> fragments;
  auto body=[&](string path){
    auto b=make_shared<Body>(filesystem::path(path).stem().string(),path,1.f,true,true,T::Identity());
    require(b->SetUp() && geo->AddBody(b),path);
    return b;
  };
  for(auto node:fs["fragments"]){
    Fragment f;
    f.bone=body(string(node["mesh"]));
    f.bone->set_body2world_pose(pose(node["start"]));
    f.jaw_offset=pose(node["offset"]);
    for(auto jaw:node["jaws"]) f.jaws.push_back(body(string(jaw)));
    fragments.push_back(f);
  }
  require(geo->SetUp(),"renderer geometry / OpenGL");
  vector<shared_ptr<Still>> cams;
  vector<shared_ptr<FocusedBasicDepthRenderer>> depths;
  for(auto node:fs["views"]){
    auto camera=make_shared<Still>(string(node["name"]),node);
    require(camera->SetUp(),"camera image");
    auto depth=make_shared<FocusedBasicDepthRenderer>(camera->name()+"_depth",geo,camera,480,.02f,1.f);
    for(auto& f:fragments) require(depth->AddReferencedBody(f.bone),"reference");
    require(depth->SetUp(),"depth renderer");
    cams.push_back(camera); depths.push_back(depth);
  }
  for(size_t i=0;i<fragments.size();++i){
    auto& f=fragments[i]; auto b=f.bone; string n=b->name();
    auto model=make_shared<RegionModel>(n+"_model",b,filesystem::path(string(fs["cache"]))/(n+".bin"),.25f,2,150,.016f,.002f,false,600);
    require(model->SetUp(),"region model "+n);
    array<bool,6> free{i!=0,i!=0,i!=0,true,i!=0,true};
    auto link=make_shared<Link>(n+"_link",b,T::Identity(),T::Identity(),b->body2world_pose(),free);
    for(size_t j=0;j<cams.size();++j){
      auto m=make_shared<RegionModality>(n+cams[j]->name(),b,cams[j],model);
      m->set_n_lines_max(150); m->ModelOcclusions(depths[j]); m->set_modeled_occlusion_threshold(.002f);
      m->set_modeled_occlusion_radius(.002f); m->set_n_unoccluded_iterations(0);
      require(m->SetUp() && link->AddModality(m),"region "+n);
      f.views.push_back(m);
    }
    require(link->SetUp(),"link "+n);
    f.optimizer=make_shared<Optimizer>(n+"_optimizer",link);
    require(f.optimizer->SetUp(),"optimizer "+n);
  }
  auto render=[&](){
    for(auto& f:fragments) for(auto& jaw:f.jaws) jaw->set_body2world_pose(f.bone->body2world_pose()*f.jaw_offset);
    for(auto& d:depths) require(d->StartRendering(),"depth rendering");
  };
  render();
  for(auto& f:fragments) for(auto& m:f.views) require(m->StartModality(0,0),"histograms");
  T previous = fragments.at(1).bone->body2world_pose();
  for(int step=0;step<int(fs["steps"]);++step){
    previous = fragments[1].bone->body2world_pose();
    render();
    for(auto& f:fragments){
      for(auto& m:f.views) require(m->CalculateCorrespondences(0,step) && m->CalculateGradientAndHessian(0,step,0),"correspondences");
      require(f.optimizer->CalculateOptimization(0,step,0),"optimization");
    }
  }
  cv::FileStorage out(argv[2],cv::FileStorage::WRITE);
  for(size_t i=0;i<fragments.size();++i){
    out<<(i==0?"T01":"T02")<<"[";
    auto matrix=fragments[i].bone->body2world_pose().matrix();
    for(int j=0;j<16;++j) out<<double(matrix(j/4,j%4));
    out<<"]";
  }
  Eigen::Matrix<float,6,6> information = Eigen::Matrix<float,6,6>::Zero();
  for (const auto& modality : fragments[1].views)
    information -= modality->hessian();
  out << "H_rotation_translation" << "[";
  for (int i=0; i<6; ++i)
    for (int j=0; j<6; ++j) out << double(information(i,j));
  out << "]" << "previous_T02" << "[";
  for (int i=0; i<4; ++i)
    for (int j=0; j<4; ++j) out << double(previous.matrix()(i,j));
  out << "]";
  return 0;
} catch(const exception& e){cerr<<e.what()<<endl;return 1;}
