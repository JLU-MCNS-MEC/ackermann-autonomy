// Immutable geometry for the projection worker. Only the mapper reads or
// writes colour, score and queue state. A snapshot pins its pages by shared_ptr.
#pragma once
#include <algorithm>
#include <chrono>
#include <memory>
#include <vector>
#include <limits>
#include <pybind11/stl.h>

struct Sample {
    float xyz[3];
    uint8_t rgb[3];
    bool queued = false;
    float score = 0;  // zero means no RGB observation (including for true gray pixels)
};
constexpr size_t page = 2048;
using Block = std::array<Sample,page>;
struct Offer { uint32_t id; uint8_t rgb[3]; float score; };
using Offers = std::vector<Offer>;
struct Projection {
    std::vector<std::shared_ptr<Block>> blocks;
    size_t count;
    const Sample &at(size_t i) const {return (*blocks[i/page])[i%page];}
};

struct Camera {
    double t[12], fx,fy,cx,cy,d[8];
    int w,h;
    Camera(Array<double> pose, Array<double> k, int width, int height):w(width),h(height) {
        if (pose.ndim()!=2 || pose.shape(0)!=4 || pose.shape(1)!=4 || k.size()!=12 ||
            w<8 || h<8) throw std::invalid_argument("Invalid RGB camera");
        std::copy_n(pose.data(),12,t);
        fx=k.data()[0]; fy=k.data()[1]; cx=k.data()[2]; cy=k.data()[3];
        std::copy_n(k.data()+4,8,d);
    }

    // Project on the rectified LiDAR support grid first. The full MJPEG sample
    // below uses the original eight-coefficient OpenCV lens model.
    bool project(const float *p, float &x,float &y,float &z,int &u,int &v) const {
        z=t[8]*p[0]+t[9]*p[1]+t[10]*p[2]+t[11];
        if (!(z>.15f && z<=35.f)) return false;
        x=(t[0]*p[0]+t[1]*p[1]+t[2]*p[2]+t[3])/z;
        y=(t[4]*p[0]+t[5]*p[1]+t[6]*p[2]+t[7])/z;
        float a=fx*x+cx+.5, b=fy*y+cy+.5;
        if (!(a>=0 && b>=0 && a<w && b<h)) return false;
        u=int(a); v=int(b);
        return true;
    }
    template<class Image>
    bool observe(const Image &image, float x,float y,float z, float confidence, Offer &out) const {
        double r=x*x+y*y;
        double radial=(1+r*(d[0]+r*(d[1]+r*d[4])))/(1+r*(d[5]+r*(d[6]+r*d[7])));
        double a=fx*(x*radial+2*d[2]*x*y+d[3]*(r+2*x*x))+cx;
        double b=fy*(y*radial+2*d[3]*x*y+d[2]*(r+2*y*y))+cy;
        if (!(a>=2 && a<w-3 && b>=2 && b<h-3)) return false;
        int i=std::lround(a), j=std::lround(b);
        for (int c=0;c<3;c++) out.rgb[c]=image(j,i,c);
        auto luma=[&](int dx,int dy){
            return (image(j+dy,i+dx,0)*77+image(j+dy,i+dx,1)*150+image(j+dy,i+dx,2)*29)/256.f;
        };
        float gray=luma(0,0);
        float contrast=std::abs(4*gray-luma(1,0)-luma(-1,0)-luma(0,1)-luma(0,-1));
        float exposure=std::clamp(std::min(gray,255-gray)/30.f,0.f,1.f);
        float central=1.f/(1.f+2.f*r);
        float detail=std::min(contrast/55.f,1.f);
        out.score=confidence*(.32f+.30f*central+.22f/(1.f+.35f*z)+.10f*exposure+.06f*detail);
        return true;
    }
};

struct Result {
    Offers offers;
    size_t tested=0, occluded=0;
};

// The worker never mutates the live map. The map and the current LiDAR
// surface must both agree that this point is visible at the RGB timestamp.
Result recolour(const Projection &snapshot, Array<double> camera_from_world,
                Array<double> k, py::array_t<uint8_t> rgb, Array<uint16_t> depth) {
    if (rgb.ndim()!=3 || rgb.shape(2)!=3 || depth.ndim()!=2 ||
        depth.shape(0)*8!=rgb.shape(0) || depth.shape(1)*8!=rgb.shape(1))
        throw std::invalid_argument("RGB and Livox grid sizes do not agree");
    Camera cam(camera_from_world,k,rgb.shape(1),rgb.shape(0));
    auto image=rgb.unchecked<3>();
    auto ranges=depth.unchecked<2>();
    Result result;
    py::gil_scoped_release release;
    const int cols=cam.w/4,rows=cam.h/4;
    const int gw=cols/2,gh=rows/2;
    std::vector<float> front(cols*rows, INFINITY);
    // Cache nearby LiDAR support. Prefer the closer object at boundaries.
    std::vector<float> near(gw*gh,INFINITY);
    for(int j=0;j<gh;j++) for(int i=0;i<gw;i++) {
        if (!ranges(j,i)) continue;
        float z=ranges(j,i)*.001f;
        for(int y=std::max(0,j-1);y<=std::min(gh-1,j+1);y++)
            for(int x=std::max(0,i-1);x<=std::min(gw-1,i+1);x++)
                near[y*gw+x]=std::min(near[y*gw+x],z);
    }
    struct Candidate {uint32_t id; int bin; float x,y,z;};
    std::vector<Candidate> candidates;
    candidates.reserve(snapshot.count/10);
    for (size_t id=0;id<snapshot.count;++id) {
        int u,v;
        float x,y,z;
        if (!cam.project(snapshot.at(id).xyz,x,y,z,u,v)) continue;
        int bin=v/4*cols+u/4;
        front[bin]=std::min(front[bin],z);
        ++result.tested;
        int grid=v/8*gw+u/8;
        float tolerance=std::min(.12f,.035f+.012f*z);
        if (std::abs(near[grid]-z)>tolerance ||
            (ranges(v/8,u/8) && std::abs(ranges(v/8,u/8)*.001f-z)>tolerance)) continue;
        candidates.push_back({uint32_t(id),bin,x,y,z});
    }
    result.offers.reserve(candidates.size()/2);
    for (const auto &p:candidates) {
        int i=p.bin%cols, j=p.bin/cols;
        if (i==0 || j==0 || i+1==cols || j+1==rows) continue;
        float closest=front[p.bin];
        for(int a=-1;a<=1;a++) for(int b=-1;b<=1;b++)
            closest=std::min(closest,front[p.bin+a*cols+b]);
        if (p.z>closest+std::min(.09f,.025f+.009f*p.z)) continue;
        Offer offer{};
        offer.id=p.id;
        float support=ranges(j/2,i/2)?1.f:.94f;
        if (cam.observe(image,p.x,p.y,p.z,support,offer)) result.offers.push_back(offer);
    }
    result.occluded=result.tested-result.offers.size();
    return result;
}
