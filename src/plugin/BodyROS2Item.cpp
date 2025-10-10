#include "BodyROS2Item.h"
#include "Format.h"
#include <cnoid/BodyItem>
#include <cnoid/ItemManager>
#include <cnoid/Link>
#include <cnoid/MessageView>
#include <cnoid/PutPropertyFunction>
#include <cnoid/Config>

#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <rclcpp/qos.hpp>

#include <type_traits>

#include "gettext.h"

using namespace cnoid;
using std::placeholders::_1;
using std::placeholders::_2;

namespace {

template<typename T, typename = void>
struct has_dispatch : std::false_type {};

template<typename T>
struct has_dispatch<T, std::void_t<decltype(std::declval<T>().dispatch(std::declval<std::function<void()>>()))>>
    : std::true_type {};

template<typename T>
std::enable_if_t<has_dispatch<T>::value> dispatch(T& obj, std::function<void()> func)
{
    obj.dispatch(func);
}

template<typename T>
std::enable_if_t<!has_dispatch<T>::value> dispatch(T& obj, std::function<void()> func)
{
    obj.start(func);
}

}


void BodyROS2Item::initializeClass(ExtensionManager *ext)
{
    ext->itemManager().registerClass<BodyROS2Item>(N_("BodyROS2Item"));
    ext->itemManager().addCreationPanel<BodyROS2Item>();
}


BodyROS2Item::BodyROS2Item()
    : os(MessageView::instance()->cout()),
      threadPoolForPublishing(10)
{
    bodyItem = nullptr;
    io = nullptr;
    jointStateUpdateRate = 100.0;
}


BodyROS2Item::BodyROS2Item(const BodyROS2Item &org)
    : ControllerItem(org),
      os(MessageView::instance()->cout()),
      threadPoolForPublishing(10)
{
    io = nullptr;
    jointStateUpdateRate = 100.0;
}


BodyROS2Item::~BodyROS2Item()
{
    stop();
}


Item *BodyROS2Item::doDuplicate() const
{
    return new BodyROS2Item(*this);
}


bool BodyROS2Item::store(Archive &archive)
{
    archive.write("body_ros_version", 0);
    archive.write("joint_state_update_rate", jointStateUpdateRate);

    return true;
}


bool BodyROS2Item::restore(const Archive &archive)
{
    archive.read({"joint_state_update_rate", "jointStateUpdateRate"},
                 jointStateUpdateRate);
    return true;
}


void BodyROS2Item::doPutProperties(PutPropertyFunction &putProperty)
{
    putProperty.decimals(2).min(0.0)("Update rate",
                                     jointStateUpdateRate,
                                     changeProperty(jointStateUpdateRate));
}


void BodyROS2Item::onTreePathChanged()
{
    bool hasValidTargetBody = false;
    if(isConnectedToRoot()){
        auto bodyItem = findOwnerItem<BodyItem>();
        if(bodyItem){
            if(bodyItem != this->bodyItem) {
                initializeRosNode(bodyItem);
            }
            hasValidTargetBody = true;
        }
    }
    if(!hasValidTargetBody){
        finalizeRosNode();
    }
}


void BodyROS2Item::initializeRosNode(BodyItem* bodyItem)
{
    finalizeRosNode();
    
    this->bodyItem = bodyItem;
    std::string name = bodyItem->name();
    std::replace(name.begin(), name.end(), '-', '_');
    rosNode = std::make_shared<rclcpp::Node>(name);

    executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor->add_node(rosNode);
    executorThread = std::thread([this](){ executor->spin(); });

    jointStatePublisher = rosNode->create_publisher<sensor_msgs::msg::JointState>(
        getROS2Name("joint_states"), 1);
}


void BodyROS2Item::finalizeRosNode()
{
    if(executor){
        executor->cancel();
        executorThread.join();
        executor->remove_node(rosNode);
        executor.reset();
    }

    rosNode.reset();

    bodyItem = nullptr;
}


bool BodyROS2Item::initialize(ControllerIO *io)
{
    if (!io->body()) {
        MessageView::instance()
            ->putln(formatR(_("BodyROS2Item \"{0}\" is invalid because it is "
                              "not assigned to a body."),
                            displayName()),
                    MessageView::WARNING);
        return false;
    }

    this->io = io;
    simulationBody = io->body();
    timeStep_ = io->worldTimeStep();
    controlTime_ = io->currentTime();

    return true;
}


double BodyROS2Item::timeStep() const
{
    return timeStep_;
}


bool BodyROS2Item::start()
{
    imageTransport = std::make_shared<image_transport::ImageTransport>(rosNode);
    // buffer of preserve currently state of joints.
    jointState.header.stamp = getStampMsgFromSec(controlTime_);
    jointState.name.resize(body()->numAllJoints());
    jointState.position.resize(body()->numAllJoints());
    jointState.velocity.resize(body()->numAllJoints());
    jointState.effort.resize(body()->numAllJoints());

    // preserve initial state of joints.
    for (size_t i = 0; i < body()->numAllJoints(); i++) {
        Link *joint = body()->joint(i);

        jointState.name[i] = joint->jointName();
        jointState.position[i] = joint->q();
        jointState.velocity[i] = joint->dq();
        jointState.effort[i] = joint->u();
    }

    createSensors(simulationBody);

    jointStateUpdatePeriod = 1.0 / jointStateUpdateRate;
    jointStateLastUpdate = io->currentTime();
    RCLCPP_DEBUG(rosNode->get_logger(),
                 "Joint state update rate %f",
                 jointStateUpdateRate);

    return true;
}


void BodyROS2Item::createSensors(BodyPtr body)
{
    using SetBoolCallback = std::function<
        void(const std::shared_ptr<std_srvs::srv::SetBool::Request>,
             std::shared_ptr<std_srvs::srv::SetBool::Response>)>;

    DeviceList<> devices = body->devices();

    forceSensors_.assign(devices.extract<ForceSensor>());
    gyroSensors_.assign(devices.extract<RateGyroSensor>());
    accelSensors_.assign(devices.extract<AccelerationSensor>());
    imus_.assign(devices.extract<Imu>());
    visionSensors_.assign(devices.extract<Camera>());
    rangeVisionSensors_.assign(devices.extract<RangeCamera>());
    rangeSensors_.assign(devices.extract<RangeSensor>());

    for (size_t i = 0; i < visionSensors_.size(); ++i) {
        if (Camera *sensor = visionSensors_[i]) {
            RangeCamera *camera = dynamic_cast<RangeCamera *>(sensor);
            if (camera) {
                rangeVisionSensors_.push_back(camera);
            }
        }
    }

    forceSensorPublishers.clear();
    forceSensorPublishers.reserve(forceSensors_.size());
    forceSensorSwitchServers.clear();
    forceSensorSwitchServers.reserve(forceSensors_.size());
    for (auto sensor : forceSensors_) {
        std::string name = getROS2Name(sensor->name());
        auto publisher
            = rosNode->create_publisher<geometry_msgs::msg::WrenchStamped>(name,
                                                                         1);
        sensor->sigStateChanged().connect([this, sensor, publisher]() {
            updateForceSensor(sensor, publisher);
        });
        forceSensorPublishers.push_back(publisher);
        SetBoolCallback requestCallback = std::bind(&BodyROS2Item::switchDevice,
                                                    this,
                                                    _1,
                                                    _2,
                                                    sensor);
        forceSensorSwitchServers.push_back(
            rosNode->create_service<std_srvs::srv::SetBool>(name + "/set_enabled",
                                                          requestCallback));
        RCLCPP_INFO(rosNode->get_logger(),
                    "Create force sensor %s",
                    sensor->name().c_str());
    }

    rateGyroSensorPublishers.clear();
    rateGyroSensorPublishers.reserve(gyroSensors_.size());
    rateGyroSensorSwitchServers.clear();
    rateGyroSensorSwitchServers.reserve(gyroSensors_.size());
    for (auto sensor : gyroSensors_) {
        std::string name = getROS2Name(sensor->name());
        auto publisher = rosNode->create_publisher<sensor_msgs::msg::Imu>(name, 1);
        sensor->sigStateChanged().connect([this, sensor, publisher]() {
            updateRateGyroSensor(sensor, publisher);
        });
        rateGyroSensorPublishers.push_back(publisher);
        SetBoolCallback requestCallback = std::bind(&BodyROS2Item::switchDevice,
                                                    this,
                                                    _1,
                                                    _2,
                                                    sensor);
        rateGyroSensorSwitchServers.push_back(
            rosNode->create_service<std_srvs::srv::SetBool>(name + "/set_enabled",
                                                          requestCallback));
        RCLCPP_INFO(rosNode->get_logger(),
                    "Create gyro sensor %s",
                    sensor->name().c_str());
    }

    accelSensorPublishers.clear();
    accelSensorPublishers.reserve(accelSensors_.size());
    accelSensorSwitchServers.clear();
    accelSensorSwitchServers.reserve(accelSensors_.size());
    for (auto sensor : accelSensors_) {
        std::string name = getROS2Name(sensor->name());
        auto publisher = rosNode->create_publisher<sensor_msgs::msg::Imu>(name, 1);
        sensor->sigStateChanged().connect([this, sensor, publisher]() {
            updateAccelSensor(sensor, publisher);
        });
        accelSensorPublishers.push_back(publisher);
        SetBoolCallback requestCallback = std::bind(&BodyROS2Item::switchDevice,
                                                    this,
                                                    _1,
                                                    _2,
                                                    sensor);
        accelSensorSwitchServers.push_back(
            rosNode->create_service<std_srvs::srv::SetBool>(name + "/set_enabled",
                                                          requestCallback));
        RCLCPP_INFO(rosNode->get_logger(),
                    "Create accel sensor %s",
                    sensor->name().c_str());
    }

    imuPublishers.clear();
    imuPublishers.reserve(imus_.size());
    imuSwitchServers.clear();
    imuSwitchServers.reserve(imus_.size());
    for (auto sensor : imus_) {
        std::string name = getROS2Name(sensor->name());
        auto publisher = rosNode->create_publisher<sensor_msgs::msg::Imu>(name, 1);
        sensor->sigStateChanged().connect([this, sensor, publisher]() {
            updateImu(sensor, publisher);
        });
        imuPublishers.push_back(publisher);
        SetBoolCallback requestCallback = std::bind(&BodyROS2Item::switchDevice,
                                                    this,
                                                    _1,
                                                    _2,
                                                    sensor);
        imuSwitchServers.push_back(
            rosNode->create_service<std_srvs::srv::SetBool>(name + "/set_enabled",
                                                          requestCallback));
        RCLCPP_INFO(rosNode->get_logger(),
                    "Create IMU %s",
                    sensor->name().c_str());
    }

    visionSensorImagePublishers.clear();
    visionSensorImagePublishers.reserve(visionSensors_.size());
    visionSensorInfoPublishers.clear();
    visionSensorInfoPublishers.reserve(visionSensors_.size());
    visionSensorSwitchServers.clear();
    visionSensorSwitchServers.reserve(visionSensors_.size());
    for (CameraPtr sensor : visionSensors_) {
        std::string baseTopic = getROS2Name(sensor->name());
        std::string imageTopic = baseTopic + "/color/image_raw";
        auto imagePublisher = imageTransport->advertise(imageTopic, 1);
        auto infoPublisher = rosNode->create_publisher<sensor_msgs::msg::CameraInfo>(
            baseTopic + "/color/camera_info",
            rclcpp::SensorDataQoS());
        visionSensorImagePublishers.push_back(imagePublisher);
        visionSensorInfoPublishers.push_back(infoPublisher);
        sensor->sigStateChanged().connect(
            [this, sensor, imagePublisher, infoPublisher]() {
                updateVisionSensor(sensor, imagePublisher, infoPublisher);
        });
        SetBoolCallback requestCallback = std::bind(&BodyROS2Item::switchDevice,
                                                    this,
                                                    _1,
                                                    _2,
                                                    sensor);
        visionSensorSwitchServers.push_back(
            rosNode->create_service<std_srvs::srv::SetBool>(baseTopic + "/set_enabled",
                                                          requestCallback));
        RCLCPP_INFO(rosNode->get_logger(),
                    "Create RGB camera %s (%f Hz)",
                    sensor->name().c_str(),
                    sensor->frameRate());
    }

    rangeVisionSensorPublishers.clear();
    rangeVisionSensorPublishers.reserve(rangeVisionSensors_.size());
    rangeVisionSensorDepthImagePublishers.clear();
    rangeVisionSensorDepthImagePublishers.reserve(rangeVisionSensors_.size());
    rangeVisionSensorDepthInfoPublishers.clear();
    rangeVisionSensorDepthInfoPublishers.reserve(rangeVisionSensors_.size());
    rangeVisionSensorSwitchServers.clear();
    rangeVisionSensorSwitchServers.reserve(rangeVisionSensors_.size());
    for (auto sensor : rangeVisionSensors_) {
        std::string baseTopic = getROS2Name(sensor->name());

        // Point cloud publisher: /depth/color/points
        auto pointCloudPublisher = rosNode->create_publisher<sensor_msgs::msg::PointCloud2>(
            baseTopic + "/depth/color/points", 1);
        rangeVisionSensorPublishers.push_back(pointCloudPublisher);

        // Depth image publisher: /depth/image_raw
        std::string depthImageTopic = baseTopic + "/depth/image_raw";
        auto depthImagePublisher = imageTransport->advertise(depthImageTopic, 1);
        rangeVisionSensorDepthImagePublishers.push_back(depthImagePublisher);

        // Depth camera info publisher: /depth/camera_info
        auto depthInfoPublisher = rosNode->create_publisher<sensor_msgs::msg::CameraInfo>(
            baseTopic + "/depth/camera_info",
            rclcpp::SensorDataQoS());
        rangeVisionSensorDepthInfoPublishers.push_back(depthInfoPublisher);

        sensor->sigStateChanged().connect(
            [this, sensor, pointCloudPublisher, depthImagePublisher, depthInfoPublisher]() {
                updateRangeVisionSensor(sensor, pointCloudPublisher,
                                       depthImagePublisher, depthInfoPublisher);
        });

        // adds a server only for the camera whose type is COLOR_DEPTH or POINT_CLOUD.
        // Without this exception, a new service server may be a duplicate
        // of one added to 'visionSensorSwitchServers'.
        if (sensor->imageType() == Camera::NO_IMAGE) {
            SetBoolCallback requestCallback
                = std::bind(&BodyROS2Item::switchDevice, this, _1, _2, sensor);
            rangeVisionSensorSwitchServers.push_back(
                rosNode->create_service<std_srvs::srv::SetBool>(
                    baseTopic + "/set_enabled", requestCallback));
            RCLCPP_INFO(rosNode->get_logger(),
                        "Create depth camera %s (%f Hz)",
                        sensor->name().c_str(),
                        sensor->frameRate());
        } else {
            RCLCPP_INFO(rosNode->get_logger(),
                        "Create RGBD camera %s (%f Hz)",
                        sensor->name().c_str(),
                        sensor->frameRate());
        }
    }

    rangeSensorPublishers.clear();
    rangeSensorPublishers.reserve(rangeSensors_.size());
    rangeSensorSwitchServers.clear();
    rangeSensorSwitchServers.reserve(rangeSensors_.size());
    rangeSensorPcPublishers.clear();
    rangeSensorPcPublishers.reserve(rangeSensors_.size());
    rangeSensorPcSwitchServers.clear();
    rangeSensorPcSwitchServers.reserve(rangeSensors_.size());
    for (auto sensor : rangeSensors_) {
        if (sensor->pitchRange() > 0.0){
            std::string name = getROS2Name(sensor->name());
            auto pc_publisher = rosNode->create_publisher<
                sensor_msgs::msg::PointCloud2>(name + "/point_cloud", 1);
            sensor->sigStateChanged().connect([this, sensor, pc_publisher]() {
                update3DRangeSensor(sensor, pc_publisher);
            });
            rangeSensorPcPublishers.push_back(pc_publisher);
            SetBoolCallback requestCallback
                = std::bind(&BodyROS2Item::switchDevice, this, _1, _2, sensor);
            rangeSensorPcSwitchServers.push_back(
                rosNode->create_service<std_srvs::srv::SetBool>(
                    name + "/set_enabled", requestCallback));
            RCLCPP_DEBUG(rosNode->get_logger(),
                         "Create 3d range sensor %s (%f Hz)",
                         sensor->name().c_str(),
                         sensor->scanRate());
        } else {
            std::string name = getROS2Name(sensor->name());
            auto publisher = rosNode->create_publisher<
                sensor_msgs::msg::LaserScan>(name + "/scan", 1);
            sensor->sigStateChanged().connect([this, sensor, publisher]() {
                updateRangeSensor(sensor, publisher);
            });
            rangeSensorPublishers.push_back(publisher);
            SetBoolCallback requestCallback
                = std::bind(&BodyROS2Item::switchDevice, this, _1, _2, sensor);
            rangeSensorSwitchServers.push_back(
                rosNode->create_service<std_srvs::srv::SetBool>(
                    name + "/set_enabled", requestCallback));
            RCLCPP_DEBUG(rosNode->get_logger(),
                         "Create 2d range sensor %s (%f Hz)",
                         sensor->name().c_str(),
                         sensor->scanRate());
        }
    }
}

bool BodyROS2Item::control()
{
    controlTime_ = io->currentTime();
    double updateSince = controlTime_ - jointStateLastUpdate;

    if (updateSince > jointStateUpdatePeriod) {
        // publish current joint states
        jointState.header.stamp = getStampMsgFromSec(controlTime_);

        for (int i = 0; i < body()->numAllJoints(); i++) {
            Link *joint = body()->joint(i);

            jointState.position[i] = joint->q();
            jointState.velocity[i] = joint->dq();
            jointState.effort[i] = joint->u();
        }

        jointStatePublisher->publish(jointState);
        jointStateLastUpdate += jointStateUpdatePeriod;
    }

    return true;
}


void BodyROS2Item::updateForceSensor(
    ForceSensor* sensor,
    rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr publisher)
{
    if (!sensor->on()) {
        return;
    }
    
    auto wrench = std::make_shared<geometry_msgs::msg::WrenchStamped>();
    wrench->header.stamp = getStampMsgFromSec(io->currentTime());
    wrench->header.frame_id = sensor->name();
    wrench->wrench.force.x = sensor->F()[0] / 1000.0;
    wrench->wrench.force.y = sensor->F()[1] / 1000.0;
    wrench->wrench.force.z = sensor->F()[2] / 1000.0;
    wrench->wrench.torque.x = sensor->F()[3] / 1000.0;
    wrench->wrench.torque.y = sensor->F()[4] / 1000.0;
    wrench->wrench.torque.z = sensor->F()[5] / 1000.0;

    
    dispatch(threadPoolForPublishing, [publisher, wrench]{ publisher->publish(*wrench); });
}


void BodyROS2Item::updateRateGyroSensor(
    RateGyroSensor* sensor,
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher)
{
    if (!sensor->on()) {
        return;
    }
    auto imu = std::make_shared<sensor_msgs::msg::Imu>();
    imu->header.stamp = getStampMsgFromSec(io->currentTime());
    imu->header.frame_id = sensor->name();
    imu->angular_velocity.x = sensor->w()[0];
    imu->angular_velocity.y = sensor->w()[1];
    imu->angular_velocity.z = sensor->w()[2];

    dispatch(threadPoolForPublishing, [publisher, imu]{ publisher->publish(*imu); });
}


void BodyROS2Item::updateAccelSensor(
    AccelerationSensor* sensor,
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher)
{
    if (!sensor->on()) {
        return;
    }
    
    auto imu = std::make_shared<sensor_msgs::msg::Imu>();
    imu->header.stamp = getStampMsgFromSec(io->currentTime());
    imu->header.frame_id = sensor->name();
    imu->linear_acceleration.x = sensor->dv()[0] / 10.0;
    imu->linear_acceleration.y = sensor->dv()[1] / 10.0;
    imu->linear_acceleration.z = sensor->dv()[2] / 10.0;

    dispatch(threadPoolForPublishing, [publisher, imu]{ publisher->publish(*imu); });
}


void BodyROS2Item::updateImu(
    Imu* sensor,
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher)
{
    if (!sensor->on()) {
        return;
    }
    auto imu = std::make_shared<sensor_msgs::msg::Imu>();
    imu->header.stamp = getStampMsgFromSec(io->currentTime());
    imu->header.frame_id = sensor->name();
    imu->angular_velocity.x = sensor->w()[0];
    imu->angular_velocity.y = sensor->w()[1];
    imu->angular_velocity.z = sensor->w()[2];
    imu->linear_acceleration.x = sensor->dv()[0] / 10.0;
    imu->linear_acceleration.y = sensor->dv()[1] / 10.0;
    imu->linear_acceleration.z = sensor->dv()[2] / 10.0;

    dispatch(threadPoolForPublishing, [publisher, imu]{ publisher->publish(*imu); });
}


void BodyROS2Item::updateVisionSensor(
    Camera* sensor,
    image_transport::Publisher imagePublisher,
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr infoPublisher)
{
    if (!sensor->on()) {
        return;
    }

    auto image = std::make_shared<sensor_msgs::msg::Image>();
    image->header.stamp = getStampMsgFromSec(io->currentTime());
    image->header.frame_id = sensor->name();
    image->height = sensor->image().height();
    image->width = sensor->image().width();
    if (sensor->image().numComponents() == 3){
        image->encoding = "rgb8";
    } else if (sensor->image().numComponents() == 1) {
        image->encoding = "mono8";
    } else {
        RCLCPP_WARN(rosNode->get_logger(),
                    "unsupported image component number: %i",
                    sensor->image().numComponents());
    }
    image->is_bigendian = 0;
    image->step = sensor->image().width() * sensor->image().numComponents();
    image->data.resize(image->step * image->height);
    std::memcpy(&(image->data[0]),
                &(sensor->image().pixels()[0]),
                image->step * image->height);

    // Create CameraInfo
    auto cameraInfo = std::make_shared<sensor_msgs::msg::CameraInfo>();
    cameraInfo->header = image->header;
    cameraInfo->height = image->height;
    cameraInfo->width = image->width;
    cameraInfo->distortion_model = "plumb_bob";

    // Calculate focal length from FOV
    // fx = fy = (width / 2) / tan(fov / 2)
    double fov = sensor->fieldOfView();
    double fx = (image->width / 2.0) / std::tan(fov / 2.0);
    double fy = fx;
    double cx = image->width / 2.0 - 0.5;
    double cy = image->height / 2.0 - 0.5;

    // K: Camera intrinsic matrix
    cameraInfo->k[0] = fx;  cameraInfo->k[1] = 0.0; cameraInfo->k[2] = cx;
    cameraInfo->k[3] = 0.0; cameraInfo->k[4] = fy;  cameraInfo->k[5] = cy;
    cameraInfo->k[6] = 0.0; cameraInfo->k[7] = 0.0; cameraInfo->k[8] = 1.0;

    // D: Distortion parameters (assume no distortion)
    cameraInfo->d.resize(5, 0.0);

    // R: Rectification matrix (identity for monocular camera)
    cameraInfo->r[0] = 1.0; cameraInfo->r[1] = 0.0; cameraInfo->r[2] = 0.0;
    cameraInfo->r[3] = 0.0; cameraInfo->r[4] = 1.0; cameraInfo->r[5] = 0.0;
    cameraInfo->r[6] = 0.0; cameraInfo->r[7] = 0.0; cameraInfo->r[8] = 1.0;

    // P: Projection matrix
    cameraInfo->p[0]  = fx;  cameraInfo->p[1]  = 0.0; cameraInfo->p[2]  = cx;  cameraInfo->p[3]  = 0.0;
    cameraInfo->p[4]  = 0.0; cameraInfo->p[5]  = fy;  cameraInfo->p[6]  = cy;  cameraInfo->p[7]  = 0.0;
    cameraInfo->p[8]  = 0.0; cameraInfo->p[9]  = 0.0; cameraInfo->p[10] = 1.0; cameraInfo->p[11] = 0.0;

    dispatch(threadPoolForPublishing, [imagePublisher, infoPublisher, image, cameraInfo]{
        imagePublisher.publish(image);
        if (infoPublisher) {
            infoPublisher->publish(*cameraInfo);
        }
    });
}


void BodyROS2Item::updateRangeVisionSensor(
    RangeCamera* sensor,
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointCloudPublisher,
    image_transport::Publisher depthImagePublisher,
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr depthInfoPublisher)
{
    if (!sensor->on()) {
        return;
    }

    auto pointCloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
    pointCloud->header.stamp = getStampMsgFromSec(io->currentTime());
    pointCloud->header.frame_id = sensor->name();
    pointCloud->width = sensor->resolutionX();
    pointCloud->height = sensor->resolutionY();
    pointCloud->is_bigendian = false;
    pointCloud->is_dense = false;
    if (sensor->imageType() == cnoid::Camera::COLOR_IMAGE) {
        pointCloud->fields.resize(4);
        pointCloud->fields[3].name = "rgb";
        pointCloud->fields[3].offset = 12;
        pointCloud->fields[3].count = 1;
        pointCloud->fields[3].datatype = sensor_msgs::msg::PointField::FLOAT32;
        /*
          pointCloud->fields[3].name = "r";
          pointCloud->fields[3].offset = 12;
          pointCloud->fields[3].datatype = sensor_msgs::PointField::UINT8;
          pointCloud->fields[3].count = 1;
          pointCloud->fields[4].name = "g";
          pointCloud->fields[4].offset = 13;
          pointCloud->fields[4].datatype = sensor_msgs::PointField::UINT8;
          pointCloud->fields[4].count = 1;
          pointCloud->fields[5].name = "b";
          pointCloud->fields[5].offset = 14;
          pointCloud->fields[5].datatype = sensor_msgs::PointField::UINT8;
          pointCloud->fields[5].count = 1;
        */
        pointCloud->point_step = 16;
    } else {
        pointCloud->fields.resize(3);
        pointCloud->point_step = 12;
    }
    pointCloud->row_step = pointCloud->point_step * pointCloud->width;

    pointCloud->fields[0].name = "x";
    pointCloud->fields[0].offset = 0;
    pointCloud->fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
    pointCloud->fields[0].count = 1;
    pointCloud->fields[1].name = "y";
    pointCloud->fields[1].offset = 4;
    pointCloud->fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
    pointCloud->fields[1].count = 1;
    pointCloud->fields[2].name = "z";
    pointCloud->fields[2].offset = 8;
    pointCloud->fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
    pointCloud->fields[2].count = 1;
    const std::vector<Vector3f> &points = sensor->constPoints();
    const unsigned char *pixels = sensor->constImage().pixels();
    pointCloud->data.resize(pointCloud->width * pointCloud->height * pointCloud->point_step);
    unsigned char *dst = (unsigned char *) &(pointCloud->data[0]);

    std::optional<Matrix3f> Ro;
    if(!sensor->opticalFrameRotation().isIdentity()){
        Ro = sensor->opticalFrameRotation().cast<float>();
    }

    for (size_t j = 0; j < points.size(); ++j) {
        Vector3f point = points[j];

        // transforms a point into the Choreonoid-default camera coordinate 
        // if optical frame rotation is set
        if (Ro) {
            // image frame = optical frame rotation (Ro) * camera frame
            // => camera frame = Ro^T * image frame
            point = Ro.value().transpose() * point;
        }

        // converts camera coordinate from Choreonoid to ROS (URDF)
        //   Choreonoid: X-right, Y-upward, Z-backward
        //   ROS (URDF): X-right, Y-downward, Z-forward
        const float x = point.x();
        const float y = - point.y();
        const float z = - point.z();

        std::memcpy(&dst[0], &x, 4);
        std::memcpy(&dst[4], &y, 4);
        std::memcpy(&dst[8], &z, 4);
        if (sensor->imageType() == cnoid::Camera::COLOR_IMAGE) {
            dst[14] = *pixels++;
            dst[13] = *pixels++;
            dst[12] = *pixels++;
            dst[15] = 0;
        }
        dst += pointCloud->point_step;
    }

    // Generate depth image (32FC1 format in meters)
    auto depthImage = std::make_shared<sensor_msgs::msg::Image>();
    depthImage->header = pointCloud->header;
    depthImage->height = sensor->resolutionY();
    depthImage->width = sensor->resolutionX();
    depthImage->encoding = "32FC1";
    depthImage->is_bigendian = false;
    depthImage->step = depthImage->width * sizeof(float);
    depthImage->data.resize(depthImage->step * depthImage->height);

    float* depthData = reinterpret_cast<float*>(depthImage->data.data());
    for (size_t j = 0; j < points.size(); ++j) {
        Vector3f point = points[j];

        // Apply optical frame rotation if set
        if (Ro) {
            point = Ro.value().transpose() * point;
        }

        // Calculate depth as the distance from camera (Z-axis in ROS camera frame)
        // In Choreonoid: Z-backward, so we use -point.z() as depth
        // But for proper depth image, we want the actual distance
        float depth = std::sqrt(point.x() * point.x() +
                               point.y() * point.y() +
                               point.z() * point.z());
        depthData[j] = depth;
    }

    // Generate depth camera info
    auto depthCameraInfo = std::make_shared<sensor_msgs::msg::CameraInfo>();
    depthCameraInfo->header = pointCloud->header;
    depthCameraInfo->height = depthImage->height;
    depthCameraInfo->width = depthImage->width;
    depthCameraInfo->distortion_model = "plumb_bob";

    // Calculate focal length from FOV (assuming sensor has this info)
    // For RangeCamera, we can estimate from resolution and field of view
    double fov = sensor->fieldOfView();
    double fx = (depthImage->width / 2.0) / std::tan(fov / 2.0);
    double fy = fx;
    double cx = depthImage->width / 2.0 - 0.5;
    double cy = depthImage->height / 2.0 - 0.5;

    // K: Camera intrinsic matrix
    depthCameraInfo->k[0] = fx;  depthCameraInfo->k[1] = 0.0; depthCameraInfo->k[2] = cx;
    depthCameraInfo->k[3] = 0.0; depthCameraInfo->k[4] = fy;  depthCameraInfo->k[5] = cy;
    depthCameraInfo->k[6] = 0.0; depthCameraInfo->k[7] = 0.0; depthCameraInfo->k[8] = 1.0;

    // D: Distortion parameters (assume no distortion)
    depthCameraInfo->d.resize(5, 0.0);

    // R: Rectification matrix (identity for monocular camera)
    depthCameraInfo->r[0] = 1.0; depthCameraInfo->r[1] = 0.0; depthCameraInfo->r[2] = 0.0;
    depthCameraInfo->r[3] = 0.0; depthCameraInfo->r[4] = 1.0; depthCameraInfo->r[5] = 0.0;
    depthCameraInfo->r[6] = 0.0; depthCameraInfo->r[7] = 0.0; depthCameraInfo->r[8] = 1.0;

    // P: Projection matrix
    depthCameraInfo->p[0]  = fx;  depthCameraInfo->p[1]  = 0.0; depthCameraInfo->p[2]  = cx;  depthCameraInfo->p[3]  = 0.0;
    depthCameraInfo->p[4]  = 0.0; depthCameraInfo->p[5]  = fy;  depthCameraInfo->p[6]  = cy;  depthCameraInfo->p[7]  = 0.0;
    depthCameraInfo->p[8]  = 0.0; depthCameraInfo->p[9]  = 0.0; depthCameraInfo->p[10] = 1.0; depthCameraInfo->p[11] = 0.0;

    // Publish all three messages
    dispatch(threadPoolForPublishing, [pointCloudPublisher, pointCloud,
                                       depthImagePublisher, depthImage,
                                       depthInfoPublisher, depthCameraInfo]{
        pointCloudPublisher->publish(*pointCloud);
        depthImagePublisher.publish(depthImage);
        if (depthInfoPublisher) {
            depthInfoPublisher->publish(*depthCameraInfo);
        }
    });
}


void BodyROS2Item::updateRangeSensor(
    RangeSensor* sensor,
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher)
{
    if (!sensor->on()) {
        return;
    }
    
    auto laserScan = std::make_shared<sensor_msgs::msg::LaserScan>();
    laserScan->header.stamp = getStampMsgFromSec(io->currentTime());
    laserScan->header.frame_id = sensor->name();
    laserScan->range_max = sensor->maxDistance();
    laserScan->range_min = sensor->minDistance();
    if (sensor->yawRange() == 0.0) {
        laserScan->angle_max = sensor->pitchRange() / 2.0;
        laserScan->angle_min = -sensor->pitchRange() / 2.0;
        laserScan->angle_increment = sensor->pitchStep();
    } else {
        laserScan->angle_max = sensor->yawRange() / 2.0;
        laserScan->angle_min = -sensor->yawRange() / 2.0;
        laserScan->angle_increment = sensor->yawStep();
    }

    const auto& rangeData = sensor->constRangeData();
    laserScan->ranges.resize(rangeData.size());
    //laserScan->intensities.resize(rangeData.size());
    for (size_t i = 0; i < rangeData.size(); ++i) {
        laserScan->ranges[i] = rangeData[i];
        //laserScan->intensities[i] = -900000;
    }

    dispatch(threadPoolForPublishing, [publisher, laserScan]{ publisher->publish(*laserScan); });
}

static inline void addPointToPointCloud
(double yawAngle, double pitchAngle, double distance, const std::optional<Matrix3f>& Ro, unsigned char* dst)
{
    double cosPitch = std::cos(pitchAngle);
    Vector3f p;
    p.x() = distance *  cosPitch * std::sin(-yawAngle);
    p.y() = distance * std::sin(pitchAngle);
    p.z() = -distance * cosPitch * std::cos(yawAngle);
    if(Ro){
        p = (*Ro) * p;
    }
    std::memcpy(&dst[0], &p.x(), 4);
    std::memcpy(&dst[4], &p.y(), 4);
    std::memcpy(&dst[8], &p.z(), 4);
}
    


void BodyROS2Item::update3DRangeSensor(
    RangeSensor* sensor,
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher)
{
    if (!sensor->on()) {
        return;
    }

    auto pointCloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
    constexpr int pointStep = 12;

    // Header Info
    pointCloud->header.stamp = getStampMsgFromSec(io->currentTime());
    pointCloud->header.frame_id = sensor->name();
    pointCloud->height = 1;
    pointCloud->fields.resize(3);
    pointCloud->fields[0].name = "x";
    pointCloud->fields[0].offset = 0;
    pointCloud->fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
    pointCloud->fields[0].count = 1;
    pointCloud->fields[1].name = "y";
    pointCloud->fields[1].offset = 4;
    pointCloud->fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
    pointCloud->fields[1].count = 1;
    pointCloud->fields[2].name = "z";
    pointCloud->fields[2].offset = 8;
    pointCloud->fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
    pointCloud->fields[2].count = 1;
    pointCloud->is_bigendian = false;
    pointCloud->point_step = pointStep;
    pointCloud->is_dense = true;

    const auto& rangeData = sensor->constRangeData();
    auto& pointCloudData = pointCloud->data;
    pointCloudData.resize(rangeData.size() * pointCloud->point_step);
    unsigned char* dst = (unsigned char*)&(pointCloudData[0]);

    std::optional<Matrix3f> Ro;
    if(!sensor->opticalFrameRotation().isIdentity()){
        Ro = sensor->opticalFrameRotation().cast<float>();
    }

    int numPoints = 0;
    double maxDistance = sensor->maxDistance();

#if CNOID_VERSION >= 0x020300
    for(int i=0; i < rangeData.size(); ++i){
        double distance = rangeData[i];
        if(distance <= maxDistance){
            Vector2 angles = sensor->getSphericalAngle(i);
            double yawAngle = angles[0];
            double pitchAngle = angles[1];
            addPointToPointCloud(yawAngle, pitchAngle, distance, Ro, dst);
            dst += pointStep;
            ++numPoints;
        }
    }
#else
    const int numPitchSamples = sensor->numPitchSamples();
    const double minPitchAngle = -sensor->pitchRange() / 2.0;
    const double pitchStep = sensor->pitchStep();
    const int numYawSamples = sensor->numYawSamples();
    const double minYawAngle = -sensor->yawRange() / 2.0;
    const double yawStep = sensor->yawStep();
    
    for(int pitchIndex = 0; pitchIndex < numPitchSamples; ++pitchIndex){
        const double pitchAngle = pitchIndex * pitchStep + minPitchAngle;
        const double cosPitchAngle = cos(pitchAngle);
        const double sinPitchAngle = sin(pitchAngle);
        const int pitchTopIndex = pitchIndex * numYawSamples;

        for (int yawIndex = 0; yawIndex < numYawSamples; ++yawIndex) {
            const double distance = rangeData[pitchTopIndex + yawIndex];
            if(distance <= maxDistance){
                const double yawAngle = yawIndex * yawStep + minYawAngle;
                addPointToPointCloud(yawAngle, pitchAngle, distance, Ro, dst);
                dst += pointStep;
                ++numPoints;
            }
        }
    }
#endif

    pointCloudData.resize(numPoints * pointStep);
    pointCloud->width = numPoints;
    pointCloud->row_step = pointCloudData.size();

    dispatch(threadPoolForPublishing, [publisher, pointCloud]{ publisher->publish(*pointCloud); });
}


void BodyROS2Item::switchDevice(
    std_srvs::srv::SetBool::Request::ConstSharedPtr request,
    std_srvs::srv::SetBool::Response::SharedPtr response,
    Device* sensor)
{
    sensor->on(request->data);
    response->success = (request->data == sensor->on());
}


builtin_interfaces::msg::Time BodyROS2Item::getStampMsgFromSec(double sec)
{
    builtin_interfaces::msg::Time msg;
    msg.sec = int(sec);
    msg.nanosec = (sec - int(sec)) * 1000000000;
    return msg;
}


std::string BodyROS2Item::getROS2Name(const std::string &name) const {
    std::string rosName = std::string(rosNode->get_fully_qualified_name()) + "/" + name;
    std::replace(rosName.begin(), rosName.end(), '-', '_');
    return rosName;
}
