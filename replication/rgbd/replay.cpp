// 输入白名单只含压缩图像、深度、相机模型和时间。无位姿、先验和历史特征。
#include <rtabmap/core/Compression.h>
#include <rtabmap/core/Odometry.h>
#include <rtabmap/core/SensorData.h>
#include <sqlite3.h>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <memory>
using namespace rtabmap;

int main(int argc,char **argv){
    if(argc!=6) return 2;
    std::string mode=argv[2];
    if(mode!="F2M" && mode!="F2F") return 2;
    cv::setNumThreads(1);
    cv::setRNGSeed(std::stoi(argv[3]));
    std::srand(std::stoi(argv[3]));
    sqlite3 *db=nullptr;
    if(sqlite3_open_v2(argv[1],&db,SQLITE_OPEN_READONLY,nullptr)!=SQLITE_OK) return 3;
    sqlite3_stmt *q=nullptr;
    const char *sql="SELECT n.stamp,d.image,d.depth,d.calibration FROM Node n JOIN Data d ON n.id=d.id ORDER BY n.stamp";
    if(sqlite3_prepare_v2(db,sql,-1,&q,nullptr)!=SQLITE_OK) return 4;
    ParametersMap params{{"Odom/Strategy",mode=="F2M"?"0":"1"},{"Odom/ResetCountdown","0"},
                         {"Vis/CorType",mode=="F2M"?"0":"1"},{"Vis/BundleAdjustment","0"}};
    std::unique_ptr<Odometry> odom(Odometry::create(params));
    if(!odom || int(odom->getType())!=(mode=="F2M"?0:1)) return 5;
    std::ofstream csv(argv[5]);
    csv<<"i,t,ok,x,y,z,ms,fx,fy,cx,cy\n"<<std::setprecision(15);
    int i=0,limit=std::stoi(argv[4]),rc=0;
    double last=-1;
    while(i<limit && (rc=sqlite3_step(q))==SQLITE_ROW){
        auto blob=[&](int col){
            auto p=static_cast<const unsigned char*>(sqlite3_column_blob(q,col));
            if(!p) throw std::runtime_error("缺帧");
            return std::vector<unsigned char>(p,p+sqlite3_column_bytes(q,col));
        };
        double stamp=sqlite3_column_double(q,0);
        if(stamp<=last) return 6;
        last=stamp;
        CameraModel model;
        auto cal=blob(3);
        if(model.deserialize(cal)!=cal.size() || !model.isValidForProjection()) return 7;
        auto rgb=uncompressImage(blob(1)),depth=uncompressImage(blob(2));
        if(rgb.empty() || depth.empty() || rgb.size()!=depth.size()) return 8;
        SensorData frame(rgb,depth,model,++i,stamp);
        auto t=std::chrono::steady_clock::now();
        auto p=odom->process(frame);
        auto ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t).count();
        csv<<i<<","<<stamp<<","<<!p.isNull()<<",";
        if(!p.isNull()) csv<<p.x()<<","<<p.y()<<","<<p.z();
        else csv<<",,";
        csv<<","<<ms<<","<<model.fx()<<","<<model.fy()<<","<<model.cx()<<","<<model.cy()<<std::endl;
    }
    sqlite3_finalize(q);
    sqlite3_close(db);
    return i && csv.good() && (i==limit || rc==SQLITE_DONE)?0:9;
}
