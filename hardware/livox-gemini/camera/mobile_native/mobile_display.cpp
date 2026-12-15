#include <OgreSimpleRenderable.h>
#include <OgreHardwareBufferManager.h>
#include <OgreMaterialManager.h>
#include <OgreSceneNode.h>
#include <OgreTechnique.h>
#include <OgrePass.h>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/ros_topic_display.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <std_msgs/msg/u_int32_multi_array.hpp>
#include <std_msgs/msg/empty.hpp>
#include <array>
#include <cstring>
#include <unordered_map>
#include <unordered_set>

namespace mobile_native {
using Delta=std_msgs::msg::UInt32MultiArray;
constexpr size_t capacity=8192;

// Separate vertex streams: a colour edit never touches XYZ or rebuilds geometry.
class Batch final : public Ogre::SimpleRenderable {
    Ogre::HardwareVertexBufferSharedPtr xyz, rgb;
    std::array<uint32_t,capacity> colours{};
    size_t low=capacity, high=0, contiguous=0, tail=capacity;
    void dirty(size_t begin,size_t end) {
        low=std::min(low,begin);
        high=std::max(high,end);
    }
public:
    explicit Batch(const Ogre::MaterialPtr &material) {
        setMaterial(material);
        mRenderOp.operationType=Ogre::RenderOperation::OT_POINT_LIST;
        mRenderOp.useIndexes=false;
        auto *v=mRenderOp.vertexData=OGRE_NEW Ogre::VertexData();
        v->vertexStart=0;
        v->vertexCount=0;
        v->vertexDeclaration->addElement(0,0,Ogre::VET_FLOAT3,Ogre::VES_POSITION);
        v->vertexDeclaration->addElement(1,0,Ogre::VET_COLOUR_ABGR,Ogre::VES_DIFFUSE);
        auto &manager=Ogre::HardwareBufferManager::getSingleton();
        xyz=manager.createVertexBuffer(12,capacity,Ogre::HardwareBuffer::HBU_DYNAMIC_WRITE_ONLY);
        rgb=manager.createVertexBuffer(4,capacity,Ogre::HardwareBuffer::HBU_DYNAMIC_WRITE_ONLY);
        v->vertexBufferBinding->setBinding(0,xyz);
        v->vertexBufferBinding->setBinding(1,rgb);
        setBoundingBox(Ogre::AxisAlignedBox::BOX_INFINITE);
    }
    ~Batch() override {
        if (isAttached()) detachFromParent();
        OGRE_DELETE mRenderOp.vertexData;
    }
    Ogre::Real getSquaredViewDepth(const Ogre::Camera*) const override {return 0;}
    Ogre::Real getBoundingRadius() const override {return std::numeric_limits<float>::max();}
    void append(size_t start,size_t n,const uint32_t *data) {
        std::array<uint32_t,3*capacity> coords;
        for(size_t i=0;i<n;i++) {
            std::memcpy(coords.data()+3*i,data+4*i,12);
            colours[start+i]=data[i*4+3];
        }
        xyz->writeData(start*12,n*12,coords.data(),false);
        dirty(start,start+n);
        // While replaying, the last partial block may receive newer points first.
        auto &end=mRenderOp.vertexData->vertexCount;
        if (start<=contiguous) contiguous=std::max(contiguous,start+n);
        else tail=std::min(tail,start);
        total=std::max(total,start+n);
        end=contiguous>=tail?total:contiguous;
    }
    size_t total=0;
    void patch(size_t i,uint32_t c) {
        colours[i]=c;
        dirty(i,i+1);
    }
    void flush() {
        if (low>=high) return;
        rgb->writeData(low*4,(high-low)*4,colours.data()+low,false);
        low=capacity; high=0;
    }
};

class DenseMap : public rviz_common::RosTopicDisplay<Delta> {
    std::unordered_map<size_t,std::unique_ptr<Batch>> pages_;
    Ogre::MaterialPtr material_;
    rviz_common::properties::FloatProperty *pixels_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr request_;
    float size_=0;
    bool waiting_=true;
    uint64_t next_=0,replayed_=0;
    uint32_t sequence_=0;

    void requestMap() {
        waiting_=true;
        if (request_ && isEnabled()) request_->publish(std_msgs::msg::Empty());
    }
public:
    DenseMap() {
        pixels_=new rviz_common::properties::FloatProperty(
            "Size (Pixels)",4.f,"Point diameter in pixels",this);
        pixels_->setMin(1.f);
        pixels_->setMax(12.f);
    }
    ~DenseMap() override {
        pages_.clear();
        if (material_) Ogre::MaterialManager::getSingleton().remove(material_->getHandle());
    }
    void onInitialize() override {
        RTDClass::onInitialize();
        request_=rviz_ros_node_.lock()->get_raw_node()->create_publisher<std_msgs::msg::Empty>(
            "/gemini_livox/mobile_resend",1);
        material_=Ogre::MaterialManager::getSingleton().create(
            "DenseMap_"+std::to_string(reinterpret_cast<uintptr_t>(this)),
            Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME);
        material_->setLightingEnabled(false);
        auto pass=material_->getTechnique(0)->getPass(0);
        pass->setVertexColourTracking(Ogre::TVC_DIFFUSE);
        pass->setPointSize(pixels_->getFloat());
    }
    void onEnable() override {
        RTDClass::onEnable();
        requestMap();
    }
    void update(float,float) override {
        if (material_ && pixels_->getFloat()!=size_) {
            size_=pixels_->getFloat();
            material_->getTechnique(0)->getPass(0)->setPointSize(size_);
            context_->queueRender();
        }
    }
    void reset() override {
        RTDClass::reset();
        pages_.clear();
        requestMap();
    }
    void processMessage(Delta::ConstSharedPtr msg) override {
        // All buffer changes must happen on the Qt render thread.
        Q_EMIT typeErasedMessageTaken(msg);
    }
    void processTypeErasedMessage(std::shared_ptr<const void> raw) override {
        if (!isEnabled()) return;
        if (fixed_frame_!="camera_init") {
            setStatus(rviz_common::properties::StatusProperty::Error,"Frame","Use camera_init");
            return;
        }
        auto msg=std::static_pointer_cast<const Delta>(raw);
        const auto &a=msg->data;
        if (a.size()<7 || a[0]!=0x4d415031u ||
            a.size()!=7+4ull*(uint64_t(a[3])+a[5])+2ull*a[6]) return;
        if (a[1]&1u) {
            pages_.clear();
            waiting_=false;
            next_=a[2];
            sequence_=a[1]>>1;
            replayed_=0;
        }
        if (waiting_) return;
        if ((a[1]>>1)!=sequence_ || a[2]!=next_ || a[4]!=replayed_) {
            requestMap();
            return;
        }
        sequence_=(sequence_+1)&0x7fffffffu;
        std::unordered_set<Batch*> touched;
        const auto *src=a.data()+7;
        auto append=[&](size_t start,size_t n) {
            while(n) {
                size_t i=start%capacity,take=std::min(n,capacity-i);
                auto &ptr=pages_[start/capacity];
                if (!ptr) {
                    ptr=std::make_unique<Batch>(material_);
                    scene_node_->attachObject(ptr.get());
                }
                ptr->append(i,take,src);
                touched.insert(ptr.get());
                src+=4*take;
                start+=take;
                n-=take;
            }
        };
        append(a[2],a[3]);
        append(a[4],a[5]);
        next_+=a[3];
        replayed_+=a[5];
        for (size_t j=0;j<a[6];++j,src+=2) {
            auto it=pages_.find(src[0]/capacity);
            if (it==pages_.end() || src[0]%capacity>=it->second->total) {
                requestMap();
                return;
            }
            it->second->patch(src[0]%capacity,src[1]);
            touched.insert(it->second.get());
        }
        for(auto *ptr:touched) ptr->flush();
        context_->queueRender();
    }
};
}
PLUGINLIB_EXPORT_CLASS(mobile_native::DenseMap,rviz_common::Display)
