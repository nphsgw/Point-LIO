#include "trace.h"
#include "harness_input.h"
#include "li_initialization.h"
#include "yaml_params.h"
#include <fstream>
#include <iostream>
int main(int argc,char** argv) {
    if(argc!=4) { std::cerr<<"usage: trace_preprocess_dump <input.plin> <config.yaml> <output>\n";return 2; }
    try {
        YamlParamSource params(argv[2]);readParameters(params);p_pre->lidar_type=lidar_type;
        InputReader reader(argv[1]);InputRecord rec;uint64_t index=0,count=0;
        std::ofstream out(argv[3],std::ios::binary);
        if(!out)throw std::runtime_error("cannot open dump");
        while(reader.next(rec)) {
            if(index>=trace::NONE)throw std::runtime_error("rec overflow");
            if(rec.kind!=InputRecord::IMU) {
                PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
                if(p_pre->lidar_type==AVIA)p_pre->process(to_livox(rec),cloud);
                else p_pre->process(to_pointcloud2(rec),cloud);
                trace::Bytes b;b.u32(index);b.u32(cloud->size());for(const auto& p:*cloud)b.PL(p);
                out.write(reinterpret_cast<const char*>(b.data.data()),b.data.size());
                if(!out)throw std::runtime_error("dump write failed");
                ++count;
            }
            ++index;
        }
        out.close();if(!out)throw std::runtime_error("dump close failed");
        std::cout<<"lidar="<<count<<std::endl;
    } catch(const std::exception& e) {std::cerr<<e.what()<<std::endl;return 1;}
}
