// Capture independent native exposures, without frameset synchronization or resampling.
#include <librealsense2/rs.hpp>
#include <zstd.h>
#include <algorithm>
#include <atomic>
#include <cstdint>
#include "capture_clock.hpp"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <poll.h>
#include <set>
#include <thread>
#include <vector>

namespace fs = std::filesystem;
using namespace std::chrono_literals;
static uint64_t ns(clockid_t clk) {
    timespec t{}; if(clock_gettime(clk,&t)) throw std::runtime_error("clock_gettime failed");
    return uint64_t(t.tv_sec)*1000000000+t.tv_nsec;
}
struct Kind { const char* label; rs2_stream type; int index; rs2_format format; int bytes; };
const Kind kinds[]={{"rgb",RS2_STREAM_COLOR,0,RS2_FORMAT_YUYV,2},{"depth",RS2_STREAM_DEPTH,0,RS2_FORMAT_Z16,2},
                    {"ir1",RS2_STREAM_INFRARED,1,RS2_FORMAT_Y8,1},{"ir2",RS2_STREAM_INFRARED,2,RS2_FORMAT_Y8,1}};
struct Track {
    Kind kind; fs::path prefix; double min_hz,max_hz; rs2::frame_queue queue{QUEUE_FRAMES,true}; std::atomic<unsigned> records{0};
    std::atomic<uint64_t> callback_sequence{0};
    std::atomic<unsigned> callback_gaps{0};
    CaptureClock clock;
    Track(Kind k,fs::path p,double lo,double hi):kind(k),prefix(std::move(p)),min_hz(lo),max_hz(hi){}
};
static void calibrate(const Track& track,rs2::video_stream_profile profile,
                      rs2::stream_profile color,float scale,const std::string& serial) {
    auto i=profile.get_intrinsics();auto e=profile.get_extrinsics_to(color);
    std::ofstream out(track.prefix.string()+".json");out.exceptions(std::ios::failbit|std::ios::badbit);
    out<<std::setprecision(10)<<"{\"serial\":\""<<serial<<"\",\"format\":\""<<rs2_format_to_string(profile.format())
       <<"\",\"width\":"<<i.width<<",\"height\":"<<i.height<<",\"fps\":"<<profile.fps()
       <<",\"fx\":"<<i.fx<<",\"fy\":"<<i.fy<<",\"cx\":"<<i.ppx<<",\"cy\":"<<i.ppy
       <<",\"distortion_model_id\":"<<int(i.model)<<",\"coeffs\":[";
    for(int n=0;n<5;n++)out<<(n?",":"")<<i.coeffs[n];
    out<<"],\"depth_scale_m\":"<<scale<<",\"rotation_to_rgb_column_major\":[";
    for(int n=0;n<9;n++)out<<(n?",":"")<<e.rotation[n];
    out<<"],\"translation_to_rgb_m\":["<<e.translation[0]<<","<<e.translation[1]<<","<<e.translation[2]<<"]}\n";
    out.close();
}
// Publish a reduced BMP for the existing read-only Teach dashboard.
static void preview(const fs::path& directory,const Track& track,const unsigned char* yuv) {
    auto name=track.prefix.filename().string();name.resize(name.size()-4);
    fs::path file=directory/(name+".bmp");
    auto tmp=file.string()+".tmp";
    unsigned char header[54]={0x42,0x4d};
    auto put=[&](int at,uint32_t v){for(int i=0;i<4;i++)header[at+i]=v>>(8*i);};
    put(2,54+320*240*3);put(10,54);put(14,40);put(18,320);put(22,240);header[26]=1;header[28]=24;
    std::vector<unsigned char> bgr(320*240*3);
    for(int y=0;y<240;y++)for(int x=0;x<320;x++){
        auto src=yuv+2*(2*y*640+2*x);auto dst=&bgr[((239-y)*320+x)*3];
        int l=298*(src[0]-16),u=src[1]-128,v=src[3]-128;
        dst[0]=std::clamp((l+516*u+128)/256,0,255);
        dst[1]=std::clamp((l-100*u-208*v+128)/256,0,255);
        dst[2]=std::clamp((l+409*v+128)/256,0,255);
    }
    std::ofstream out(tmp,std::ios::binary);
    if(out.write(reinterpret_cast<char*>(header),54).write(reinterpret_cast<char*>(bgr.data()),bgr.size())){
        out.close();std::error_code ec;fs::rename(tmp,file,ec);
    }
}
struct Startup {
    std::mutex mutex;
    bool acknowledged=false;
};

static void journal(Track& track,std::atomic<bool>& stop,Startup& startup,const fs::path& preview_dir) {
    std::ofstream out(track.prefix.string()+".frames",std::ios::binary);
    out.exceptions(std::ios::failbit|std::ios::badbit);
    auto last_received=ns(CLOCK_MONOTONIC);
    const size_t bytes=640*480*track.kind.bytes;
    std::vector<char> compressed(ZSTD_compressBound(bytes));
    auto invalid_clock=[&](const char* reason) {
        std::lock_guard lock(startup.mutex);
        if(!startup.acknowledged && !track.clock.recent.empty())
            std::cerr<<track.prefix.filename()<<": restarting clock warm-up ("<<reason<<")"<<std::endl;
        track.clock.invalid(startup.acknowledged,reason);
    };
    while(!stop.load()) {
        rs2::frame frame;
        if(!track.queue.try_wait_for_frame(&frame,200)){
            if(ns(CLOCK_MONOTONIC)-last_received>10000000000ULL)throw std::runtime_error("no frames for 10 seconds");
            continue;
        }
        last_received=ns(CLOCK_MONOTONIC);
        auto vf=frame.as<rs2::video_frame>();
        if(!vf || vf.get_stride_in_bytes()!=640*track.kind.bytes || vf.get_height()!=480 || vf.get_width()!=640)
            throw std::runtime_error("unexpected frame layout");
        if(frame.get_frame_timestamp_domain()!=RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME){
            invalid_clock("lost global exposure clock");
            continue;
        }
        const uint64_t mono1=ns(CLOCK_MONOTONIC), wall=ns(CLOCK_REALTIME), mono2=ns(CLOCK_MONOTONIC);
        const double stamped=frame.get_timestamp();
        if(!std::isfinite(stamped) || stamped<0){
            invalid_clock("exposure clock is not a time");
            continue;
        }
        const uint64_t native=std::llround(stamped*1e6);
        uint64_t age=0;
        if(!exposure_age(wall,native,age)){
            invalid_clock("exposure clock outside host interval");
            continue;
        }
        uint64_t tick=mono1+(mono2-mono1)/2-age;
        auto length=ZSTD_compress(compressed.data(),compressed.size(),vf.get_data(),bytes,-2);
        if(ZSTD_isError(length))throw std::runtime_error(ZSTD_getErrorName(length));
        uint64_t header[]={frame.get_frame_number(),tick,native,mono2,mono2-mono1,length};
        out.write(reinterpret_cast<const char*>(header),sizeof(header));
        out.write(compressed.data(),length);
        ++track.records;
        const uint64_t seq=frame.get_frame_number();
        {
            std::lock_guard lock(startup.mutex);
            track.clock.sequence(seq,startup.acknowledged);
            track.clock.add(seq,tick,mono2,track.min_hz,track.max_hz);
        }
        if(!preview_dir.empty() && track.kind.type==RS2_STREAM_COLOR && track.records%12==0)
            preview(preview_dir,track,static_cast<const unsigned char*>(vf.get_data()));
    }
    out.close();
}

int main(int argc,char** argv) try {
    if(argc!=14)throw std::runtime_error("expected directory and three name/serial/minimum/maximum groups");
    const fs::path directory=argv[1];
    if(!fs::is_directory(directory) || !fs::is_empty(directory))
        throw std::runtime_error("journal directory must exist and be empty");
    const auto* preview_setting=std::getenv("SX_REALSENSE_PREVIEW_DIR");
    const fs::path preview_dir=preview_setting ? preview_setting : "";
    if(!preview_dir.empty() && !fs::is_directory(preview_dir))
        throw std::runtime_error("preview directory must exist");
    std::set<std::string> names,serials;
    for(int a=2;a<argc;a+=4){
        const std::string name=argv[a],serial=argv[a+1];
        if(name.empty() || name.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-")!=std::string::npos
           || serial.empty() || serial.find_first_not_of("0123456789")!=std::string::npos
           || !names.insert(name).second || !serials.insert(serial).second)
            throw std::runtime_error("expected unique camera names and numeric device serials");
    }
    rs2::context context;
    std::vector<std::unique_ptr<Track>> tracks;
    std::vector<rs2::sensor> opened;
    std::vector<std::map<int,Track*>> routes;
    std::atomic<bool> stop{false},failed{false};
    for(int a=2;a<argc;a+=4){
        const std::string name=argv[a],serial=argv[a+1];
        const double lo=std::stod(argv[a+2]),hi=std::stod(argv[a+3]);
        if(!(lo>0 && lo<=60 && hi>=60 && std::isfinite(hi)))throw std::runtime_error("invalid rate bounds");
        auto devices=context.query_devices(); bool found=false;
        for(auto device:devices){
            if(serial!=device.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER))continue;
            found=true;
            auto sensors=device.query_sensors();
            std::map<std::string,rs2::video_stream_profile> profiles;
            std::vector<std::vector<rs2::stream_profile>> selected(sensors.size());
            std::vector<std::map<int,Track*>> local(sensors.size());
            float scale=0;
            for(size_t s=0;s<sensors.size();s++){
                if(auto depth=sensors[s].as<rs2::depth_sensor>())scale=depth.get_depth_scale();
                for(auto p:sensors[s].get_stream_profiles()){
                    auto v=p.as<rs2::video_stream_profile>();
                    if(!v || v.width()!=640 || v.height()!=480 || v.fps()!=60)continue;
                    for(auto k:kinds){
                        if(p.stream_type()!=k.type || p.stream_index()!=k.index || p.format()!=k.format || profiles.count(k.label))continue;
                        tracks.push_back(std::make_unique<Track>(k,directory/(name+"-"+k.label),lo,hi));
                        profiles.emplace(k.label,v);selected[s].push_back(p);local[s][p.unique_id()]=tracks.back().get();
                    }
                }
            }
            if(profiles.size()!=std::size(kinds) || !(scale>0))throw std::runtime_error(name+": native RGB/depth/stereo IR 60 fps mode unavailable");
            for(auto& bindings:local)for(auto& [id,t]:bindings)
                calibrate(*t,profiles.at(t->kind.label),profiles.at("rgb"),scale,serial);
            for(size_t s=0;s<sensors.size();s++)if(!selected[s].empty()){
                if(sensors[s].supports(RS2_OPTION_GLOBAL_TIME_ENABLED))sensors[s].set_option(RS2_OPTION_GLOBAL_TIME_ENABLED,1);
                sensors[s].open(selected[s]);opened.push_back(sensors[s]);routes.push_back(local[s]);
            }
        }
        if(!found)throw std::runtime_error(name+": missing serial "+serial);
    }
    for(size_t i=0;i<opened.size();i++){
        opened[i].start([route=routes[i]](rs2::frame f){
            auto it=route.find(f.get_profile().unique_id());
            if(it==route.end())return;
            auto& track=*it->second;
            const uint64_t seq=f.get_frame_number();
            const uint64_t previous=track.callback_sequence.exchange(seq);
            if(previous && seq!=previous+1)++track.callback_gaps;
            track.queue.enqueue(std::move(f));
        });
    }
    Startup startup;
    std::vector<std::thread> workers;
    for(auto& t:tracks)workers.emplace_back([&,t=t.get()]{
        try{journal(*t,stop,startup,preview_dir);}catch(const std::exception& e){std::cerr<<t->prefix.filename()<<": "<<e.what()<<std::endl;failed=true;}
    });
    const auto start=ns(CLOCK_MONOTONIC);
    while(!failed){
        {
            std::lock_guard lock(startup.mutex);
            const auto now=ns(CLOCK_MONOTONIC);
            if(!startup.acknowledged){
                const bool all_ready=std::all_of(tracks.begin(),tracks.end(),
                    [now](const auto& t){return t->clock.ready_at(now);});
                if(now-start>2000000000ULL && all_ready){
                    startup.acknowledged=true;
                    std::cout.put(static_cast<char>(tracks.size()));std::cout.flush();
                }else if(now-start>10000000000ULL){
                    for(const auto& t:tracks)if(!t->clock.ready_at(now))
                        std::cerr<<t->prefix.filename()<<": failed native 60 fps startup check ("<<t->records<<" frames)"<<std::endl;
                    failed=true;break;
                }
            }
        }
        // Any byte, end of file or a closed stdin is the caller's stop.
        pollfd fd{0,POLLIN,0};if(poll(&fd,1,20)>0 && fd.revents&(POLLIN|POLLHUP|POLLERR|POLLNVAL))break;
    }
    stop=true;
    for(auto& w:workers)w.join();
    for(auto& s:opened){s.stop();s.close();}
    bool acknowledged;
    {
        std::lock_guard lock(startup.mutex);
        acknowledged=startup.acknowledged;
    }
    if(!failed && !acknowledged){
        std::cerr<<"60 fps capture: stopped before every stream was ready; nothing was recorded"<<std::endl;
        failed=true;
    }
    // Every sequence break after readiness, beside the journals for the station consumer.
    std::ofstream summary(directory/"gaps.json");
    summary.exceptions(std::ios::failbit|std::ios::badbit);
    summary<<"{\"schema\":\"sx.native60-gaps/v1\",\"acknowledged\":"<<(acknowledged?"true":"false")<<",\"tracks\":[";
    for(size_t i=0;i<tracks.size();i++){
        const auto& t=*tracks[i];
        const auto name=t.prefix.filename().string();
        summary<<(i?",":"")<<"{\"track\":\""<<name<<"\",\"records\":"<<t.records
               <<",\"gaps\":"<<t.clock.gaps<<",\"missing\":"<<t.clock.missing
               <<",\"callback_gaps\":"<<t.callback_gaps<<"}";
        if(t.clock.gaps)
            std::cerr<<name<<": "<<t.clock.gaps<<" sequence gaps after readiness, "<<t.clock.missing<<" frames missing"<<std::endl;
        if(t.callback_gaps)std::cerr<<name<<" SDK callback discontinuities including warm-up: "<<t.callback_gaps<<std::endl;
    }
    summary<<"]}\n";
    summary.close();
    return failed?1:0;
} catch(const std::exception& e){std::cerr<<"60 fps capture: "<<e.what()<<std::endl;return 1;}
