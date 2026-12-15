// Dense map storage and ROS serialization for the mobile mapper.
#include <pybind11/numpy.h>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <array>
#include <cmath>
#include <climits>
#include <cstring>
#include <deque>
#include <unordered_map>

namespace py = pybind11;
using Markers = visualization_msgs::msg::MarkerArray;
using Scan = livox_ros_driver2::msg::CustomMsg;
template<class T> using Array = py::array_t<T, py::array::c_style | py::array::forcecast>;

// Use the installed Livox message type, without building 6700 Python objects per scan.
py::object unpack(py::bytes raw) {
    auto view = py::buffer(raw).request();
    rclcpp::SerializedMessage msg(view.size);
    auto &buf = msg.get_rcl_serialized_message();
    std::memcpy(buf.buffer, view.ptr, view.size);
    buf.buffer_length = view.size;
    Scan scan;
    rclcpp::Serialization<Scan>().deserialize_message(&msg, &scan);
    if (scan.header.frame_id != "livox_frame" || scan.points.empty()) return py::none();
    auto n = static_cast<py::ssize_t>(scan.points.size());
    Array<float> packed({n, py::ssize_t(4)});
    Array<int64_t> ticks(n);
    auto a = packed.mutable_unchecked<2>();
    auto t = ticks.mutable_unchecked<1>();
    py::ssize_t i = 0;
    uint32_t span = 0;
    for (const auto &p : scan.points) {
        span = std::max(span, p.offset_time);
        if (!(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) ||
            (p.x == 0 && p.y == 0 && p.z == 0)) continue;
        a(i,0)=p.x; a(i,1)=p.y; a(i,2)=p.z; a(i,3)=p.reflectivity;
        t(i++) = scan.timebase + p.offset_time;
    }
    return py::make_tuple(scan.timebase, scan.timebase + span,
        packed[py::slice(0,i,1)], ticks[py::slice(0,i,1)]);
}

struct Hash {
    size_t operator()(const std::array<int,3> &v) const noexcept {
        return (v[0]*73856093u) ^ (v[1]*19349663u) ^ (v[2]*83492791u);
    }
};
#include "colour.hpp"
using Clock=std::chrono::steady_clock;
struct Pending {uint32_t id; Clock::time_point when;};

class Cloud {
    std::array<std::unordered_map<std::array<int,3>, size_t, Hash>,256> shards;
    size_t count=0, sent=0, replay=0, replay_end=0;
    std::vector<std::shared_ptr<Block>> blocks;
    std::deque<Pending> patches;
    std::deque<size_t> marker_queue;
    std::vector<bool> queued;
    std::string name;
    double size;
    bool restart=true;
    uint32_t sequence=0;
    Clock::time_point first_new, replay_start;
    size_t measured_count=0, historical=0, improved=0, direct_fills=0, upgrades=0;
    Sample &at(size_t i) const {return (*blocks[i/page])[i%page];}
    void mark(size_t id) {
        if (!queued[id]) {
            queued[id]=true;
            marker_queue.push_back(id);
        }
    }
    void update(Sample &s, const Offer &o, bool history, Clock::time_point now) {
        // Hysteresis avoids repeatedly changing color due to exposure noise.
        if (o.score<=s.score+.055f) return;
        if (s.score==0) {
            ++measured_count;
            if (history) ++historical; else ++direct_fills;
        } else {
            ++upgrades;
            if (history) ++improved;
        }
        s.score=o.score;
        if (std::memcmp(s.rgb,o.rgb,3)==0) return;
        std::memcpy(s.rgb,o.rgb,3);
        ++revision;
        if (o.id < sent && !(o.id>=replay && o.id<replay_end) && !s.queued) {
            patches.push_back({o.id,now});
            s.queued=true;
        }
    }
public:
    double voxel;
    size_t revision=0;
    Cloud(std::string ns,double resolution,double point_size):
        name(ns),size(point_size),voxel(resolution) {
        if (!(voxel>0)) throw std::invalid_argument("Invalid voxel size");
    }
    void add(Array<double> xyz,Array<uint8_t> rgb,py::object measured,py::object view) {
        if (xyz.ndim()!=2 || xyz.shape(1)!=3 || rgb.ndim()!=2 || rgb.shape(1)!=3 ||
            rgb.shape(0)!=xyz.shape(0)) throw std::invalid_argument("Expected matching Nx3 arrays");
        const auto n=xyz.shape(0);
        Array<bool> mask;
        if (!measured.is_none()) mask=measured.cast<Array<bool>>();
        if (!measured.is_none() && (mask.ndim()!=1 || mask.size()!=n))
            throw std::invalid_argument("Invalid color mask");
        const bool *visible=measured.is_none()?nullptr:mask.data();
        auto p=xyz.unchecked<2>();
        auto c=rgb.unchecked<2>();
        std::unique_ptr<Camera> cam;
        py::array_t<uint8_t> image({1,1,3});
        if (!view.is_none()) {
            auto tuple=view.cast<py::tuple>();
            image=tuple[2].cast<py::array_t<uint8_t>>();
            if (image.ndim()!=3 || image.shape(2)!=3) throw std::invalid_argument("Invalid RGB image");
            cam=std::make_unique<Camera>(tuple[0].cast<Array<double>>(),tuple[1].cast<Array<double>>(),
                                         image.shape(1),image.shape(0));
        }
        auto pixels=image.unchecked<3>();
        py::gil_scoped_release release;
        const auto now=Clock::now();
        for (py::ssize_t i=0;i<n;++i) {
            std::array<int,3> key;
            for (int j=0;j<3;++j) {
                double k=std::floor(p(i,j)/voxel);
                if (!(k>=INT_MIN && k<=INT_MAX)) throw std::invalid_argument("Invalid voxel coordinate");
                key[j]=static_cast<int>(k);
            }
            auto &shard=shards[Hash{}(key)%shards.size()];
            auto [it,inserted]=shard.try_emplace(key,count);
            size_t id=it->second;
            if (inserted) {
                if (count>=UINT32_MAX) throw std::overflow_error("Map index overflow");
                if (sent==count) first_new=now;
                ++count;
                if (id/page==blocks.size()) {
                    blocks.push_back(std::make_shared<Block>());
                    queued.push_back(false);
                }
                auto &s=at(id);
                for (int j=0;j<3;++j) {
                    s.xyz[j]=p(i,j);
                    s.rgb[j]=c(i,j);
                }
                ++revision;
                if (name!="livox") mark(id/page);
            }
            if (!visible || !visible[i]) continue;
            auto &s=at(id);
            Offer o{uint32_t(id),{c(i,0),c(i,1),c(i,2)},.5f};
            if (cam) {
                float x,y,z;
                int u,v;
                if (cam->project(s.xyz,x,y,z,u,v)) {
                    Offer candidate{};
                    if (cam->observe(pixels,x,y,z,1.f,candidate)) o.score=candidate.score;
                }
            }
            if (inserted) {
                ++measured_count;
                s.score=o.score;
            } else update(s,o,false,now);
        }
    }
    Projection snapshot() const {return {blocks,count};}
    void apply(const Result &result) {
        py::gil_scoped_release release;
        auto now=Clock::now();
        for (const auto &o:result.offers) {
            if (o.id>=count) throw std::invalid_argument("Invalid map point");
            update(at(o.id),o,true,now);
        }
    }
    size_t pending() const {
        return name=="livox"?count-sent+patches.size()+replay_end-replay:marker_queue.size();
    }
    py::dict stats() const {
        using namespace pybind11::literals;
        auto now=Clock::now();
        auto age=[&](Clock::time_point start){
            return std::chrono::duration<double,std::milli>(now-start).count();
        };
        return py::dict("points"_a=count,"measured"_a=measured_count,"history_filled"_a=historical,
            "direct_filled"_a=direct_fills,"better_views"_a=upgrades,"history_improved"_a=improved,
            "new_pending"_a=count-sent,"patch_pending"_a=patches.size(),"replay_pending"_a=replay_end-replay,
            "oldest_new_ms"_a=(count>sent?age(first_new):0.),
            "oldest_patch_ms"_a=(patches.empty()?0.:age(patches.front().when)),
            "replay_ms"_a=(replay_end>replay?age(replay_start):0.));
    }
    void resend() {
        if (name!="livox") {
            for(size_t i=0;i<blocks.size();i++) mark(i);
            return;
        }
        restart=true;
        replay=0;
        // An initial subscriber may arrive long after mapping started. Put the
        // entire existing map in the replay budget, leaving fresh capacity free.
        replay_end=sent=count;
        replay_start=Clock::now();
        for (auto &p:patches) at(p.id).queued=false;
        patches.clear();
    }
    // A single reliable stream orders fresh geometry, subscriber replay and
    // coalesced (point ID, packed RGBA) patches. Never retransmit XYZ for a patch.
    py::bytes delta(size_t max_new,size_t max_patch,size_t max_replay) {
        auto fresh=std::min(max_new,count-sent), n=std::min(max_patch,patches.size());
        auto older=std::min(max_replay,replay_end-replay);
        std::vector<uint32_t> data(7+4*(older+fresh)+2*n);
        {
            py::gil_scoped_release release;
            auto *p=data.data();
            *p++=0x4d415031u;
            *p++=(sequence++ << 1) | uint32_t(restart);
            *p++=sent; *p++=fresh;
            *p++=replay; *p++=older;
            *p++=n;
            restart=false;
            auto colour=[](const Sample &s) {
                return 0xff000000u|(uint32_t(s.rgb[2])<<16)|(uint32_t(s.rgb[1])<<8)|s.rgb[0];
            };
            auto append=[&](size_t &start,size_t num){
                for(size_t j=0;j<num;++j) {
                    auto &s=at(start++);
                    std::memcpy(p,s.xyz,12);
                    p+=3;
                    *p++=colour(s);
                }
            };
            append(sent,fresh);
            append(replay,older);
            for(size_t i=0;i<n;i++) {
                auto id=patches.front().id;
                patches.pop_front();
                auto &s=at(id);
                *p++=id;
                *p++=colour(s);
                s.queued=false;
            }
        }
        return py::bytes(reinterpret_cast<const char*>(data.data()),data.size()*4);
    }
    // Standard markers are retained for the optional camera surface layer.
    py::bytes markers(size_t limit) {
        rclcpp::SerializedMessage msg;
        {
            py::gil_scoped_release release;
            Markers array;
            while (!marker_queue.empty() && array.markers.size()<limit) {
                size_t id=marker_queue.front();
                marker_queue.pop_front();
                queued[id]=false;
                auto &m=array.markers.emplace_back();
                m.header.frame_id="camera_init";
                m.ns=name;
                m.id=id;
                m.type=m.POINTS;
                m.action=m.ADD;
                m.pose.orientation.w=1.;
                m.color.a=1.f;
                m.scale.x=m.scale.y=size;
                size_t n=std::min(page,count-id*page);
                m.points.resize(n);
                m.colors.resize(n);
                for (size_t j=0;j<n;++j) {
                    const auto &s=at(id*page+j);
                    auto &p=m.points[j];
                    p.x=s.xyz[0]; p.y=s.xyz[1]; p.z=s.xyz[2];
                    auto &c=m.colors[j];
                    c.r=s.rgb[0]/255.f; c.g=s.rgb[1]/255.f; c.b=s.rgb[2]/255.f; c.a=1.f;
                }
            }
            rclcpp::Serialization<Markers>().serialize_message(&array,&msg);
        }
        return py::bytes(reinterpret_cast<char*>(msg.get_rcl_serialized_message().buffer),msg.size());
    }
    py::tuple points() const {
        auto n=static_cast<py::ssize_t>(count);
        Array<float> xyz({n,py::ssize_t(3)});
        Array<uint8_t> rgb({n,py::ssize_t(3)});
        auto *p=xyz.mutable_data();
        auto *c=rgb.mutable_data();
        {
            py::gil_scoped_release release;
            for (const auto &block:blocks) {
                for (const auto &s:*block) {
                    if (!n) break;
                    --n;
                    std::memcpy(p,s.xyz,12); p+=3;
                    std::memcpy(c,s.rgb,3); c+=3;
                }
            }
        }
        return py::make_tuple(xyz,rgb);
    }
};

PYBIND11_MODULE(mobile_cloud,m) {
    m.def("unpack",&unpack);
    py::class_<Projection>(m,"Projection").def("recolour",&recolour);
    py::class_<Result>(m,"Result").def_readonly("tested",&Result::tested)
        .def_readonly("occluded",&Result::occluded);
    py::class_<Cloud>(m,"Cloud")
        .def(py::init<std::string,double,double>())
        .def("add",&Cloud::add,py::arg("xyz"),py::arg("rgb"),py::arg("measured")=py::none(),
              py::arg("view")=py::none())
        .def("snapshot",&Cloud::snapshot)
        .def("apply",&Cloud::apply)
        .def("delta",&Cloud::delta)
        .def("stats",&Cloud::stats)
        .def("resend",&Cloud::resend)
        .def("markers",&Cloud::markers)
        .def("points",&Cloud::points)
        .def_readonly("revision",&Cloud::revision)
        .def_readonly("voxel",&Cloud::voxel)
        .def_property_readonly("pending",&Cloud::pending);
}
