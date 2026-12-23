// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/msgs/PointCloudPackedUtils.hh>
#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Physics.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/RaycastData.hh>
#include <gz/sim/components/World.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

#include "robot_gpu_camera/BatchRays.hh"
#include "robot_gpu_camera/CameraGeometry.hh"

namespace robot_gpu_camera
{
class GpuCamera : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemPostUpdate
{
public:
  void Configure(const gz::sim::Entity &model,
    const std::shared_ptr<const sdf::Element> &sdf,
    gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override
  {
    if (!ecm.Component<gz::sim::components::Model>(model))
      throw std::runtime_error("GpuCamera must be attached to a model");
    const auto width = sdf->Get<unsigned int>("width");
    const auto height = sdf->Get<unsigned int>("height");
    this->near = sdf->Get<double>("near");
    this->far = sdf->Get<double>("far");
    const double rate = sdf->Get<double>("update_rate");
    this->batch = sdf->Get<bool>("batch_rays", false).first;
    this->render = sdf->Get<bool>("depth_image", false).first;
    if (this->render)
    {
      this->depth = {848, 480, sdf->Get<double>("hfov"), sdf->Get<double>("vfov"),
        this->near, this->far, {}};
      this->imagePublisher = this->node.Advertise<gz::msgs::Image>("/camera/depth/image_raw");
      this->infoPublisher = this->node.Advertise<gz::msgs::CameraInfo>("/camera/depth/camera_info");
      if (!this->imagePublisher || !this->infoPublisher)
        throw std::runtime_error("Cannot advertise depth image and camera calibration");
    }
    if (!std::isfinite(this->near) || !std::isfinite(this->far) ||
      this->near <= 0 || this->far <= this->near || !std::isfinite(rate) || rate <= 0)
      throw std::invalid_argument("Invalid camera depth limits or rate");
    this->period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(1.0 / rate));
    if (this->period.count() <= 0)
      throw std::invalid_argument("Depth camera rate is too large");
    for (const auto &direction : CameraRays(width, height,
      sdf->Get<double>("hfov"), sdf->Get<double>("vfov")))
    {
      // Cast from the optical origin, then reject too-near first hits. Starting
      // at the near plane would incorrectly see through nearby occluders.
      this->rays.push_back({gz::math::Vector3d::Zero, direction * this->far});
    }

    // Harmonic's DART ray queries require its Bullet collision detector.
    const auto world = ecm.EntityByComponents(gz::sim::components::World());
    ecm.SetComponentData<gz::sim::components::PhysicsCollisionDetector>(world, "bullet");
    this->entity = ecm.CreateEntity();
    ecm.SetParentEntity(this->entity, model);
    ecm.CreateComponent(this->entity, gz::sim::components::ParentEntity(model));
    ecm.CreateComponent(this->entity, gz::sim::components::Name("flow_depth_rays"));
    ecm.CreateComponent(this->entity,
      gz::sim::components::Pose(sdf->Get<gz::math::Pose3d>("pose")));
    ecm.CreateComponent(this->entity, gz::sim::components::RaycastData());

    gz::msgs::InitPointCloudPacked(this->cloud, "camera_depth_frame", false,
      {{"xyz", gz::msgs::PointCloudPacked::Field::FLOAT32}});
    this->cloud.set_width(width);
    this->cloud.set_height(height);
    this->cloud.set_row_step(width * this->cloud.point_step());
    this->cloud.set_is_dense(false);
    const uint16_t endian = 1;
    this->cloud.set_is_bigendian(*reinterpret_cast<const char *>(&endian) == 0);
    this->cloud.mutable_data()->resize(height * this->cloud.row_step());
    this->publisher = this->node.Advertise<gz::msgs::PointCloudPacked>(
      sdf->Get<std::string>("topic"));
    if (!this->publisher)
      throw std::runtime_error("Cannot advertise depth camera point cloud");
    gzmsg << "FLOW depth camera: " << width << "x" << height << " navigation rays at "
          << rate << " Hz using live collision geometry.\n";
  }

  void PreUpdate(const gz::sim::UpdateInfo &info,
    gz::sim::EntityComponentManager &ecm) override
  {
    auto *data = ecm.Component<gz::sim::components::RaycastData>(this->entity);
    if (!data)
      return;
    if (info.dt < std::chrono::steady_clock::duration::zero())
      this->next = info.simTime;
    this->capture = !info.paused && info.simTime >= this->next;
    if (this->capture)
    {
      // Batched frames are cast in PostUpdate, against the poses that the timestamp names.
      data->Data().rays = this->batch ? std::vector<gz::sim::components::RayInfo>{} : this->rays;
      // Preserve the requested average rate when the physics step does not
      // divide the camera period (e.g. 1 ms physics and 30 Hz camera).
      const auto skipped = (info.simTime - this->next) / this->period;
      this->next += (skipped + 1) * this->period;
    }
    else
    {
      // Do not ray-cast on physics steps between camera frames.
      data->Data().rays.clear();
    }
  }

  void PostUpdate(const gz::sim::UpdateInfo &info,
    const gz::sim::EntityComponentManager &ecm) override
  {
    if (!this->capture)
      return;
    const bool cast = this->batch && this->caster.Cast(ecm, this->entity, this->rays,
      this->batchHits, this->render ? &this->depth : nullptr);
    if (cast && this->timing)
    {
      this->syncTotal += this->caster.LastSyncSeconds();
      this->rayTotal += this->caster.LastRaySeconds();
      this->syncMax = std::max(this->syncMax, this->caster.LastSyncSeconds());
      this->rayMax = std::max(this->rayMax, this->caster.LastRaySeconds());
      if (++this->frames % 50 == 0)
      {
        std::cerr << "FLOW depth camera timing over 50 frames, " << this->caster.Objects()
              << " collisions: sync mean " << 20 * this->syncTotal << " ms max "
              << 1000 * this->syncMax << " ms; rays mean " << 20 * this->rayTotal
              << " ms max " << 1000 * this->rayMax << " ms" << std::endl;
        this->syncTotal = this->rayTotal = this->syncMax = this->rayMax = 0;
      }
    }
    if (this->batch && !cast)
    {
      gzwarn << "Unsupported camera collision geometry; using Gazebo physics rays.\n";
      this->batch = false;  // Gazebo casts from the next PreUpdate; this frame is skipped.
      return;
    }
    const auto *data = ecm.Component<gz::sim::components::RaycastData>(this->entity);
    if (!data || (!this->batch && data->Data().results.size() != this->rays.size()))
    {
      if (!this->warned)
        gzerr << "depth camera received no physics ray results. Check DART/Bullet support.\n";
      this->warned = true;
      return;
    }
    auto *bytes = this->cloud.mutable_data()->data();
    const auto &hits = this->batch ? this->batchHits : data->Data().results;
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const bool nativeImage = this->render && (!cast || this->depth.pixels.empty());
    if (nativeImage)
      this->depth.pixels.resize(this->rays.size());
    for (size_t i = 0; i < this->rays.size(); ++i)
    {
      const auto &hit = hits[i];
      float xyz[3] = {nan, nan, nan};
      if (std::isfinite(hit.fraction) && hit.fraction >= 0 && hit.fraction <= 1 &&
        ValidDepth(hit.point, this->near, this->far))
      {
        xyz[0] = static_cast<float>(hit.point.X());
        xyz[1] = static_cast<float>(hit.point.Y());
        xyz[2] = static_cast<float>(hit.point.Z());
      }
      std::memcpy(bytes + i * this->cloud.point_step(), xyz, sizeof(xyz));
      if (nativeImage) this->depth.pixels[i] = xyz[0];
    }
    const auto sec = std::chrono::duration_cast<std::chrono::seconds>(info.simTime);
    const auto nsec = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime - sec);
    auto *stamp = this->cloud.mutable_header()->mutable_stamp();
    stamp->set_sec(sec.count());
    stamp->set_nsec(nsec.count());
    this->publisher.Publish(this->cloud);
    if (this->render)
      PublishImage(nativeImage ? cloud.width() : depth.width,
        nativeImage ? cloud.height() : depth.height);
  }

private:
  void PublishImage(unsigned width, unsigned height)
  {
    if (image.width() != width || image.height() != height)
    {
      image.Clear();
      calibration.Clear();
      image.set_width(width);
      image.set_height(height);
      image.set_step(width * sizeof(float));
      image.set_pixel_format_type(gz::msgs::R_FLOAT32);
      auto *frame = image.mutable_header()->add_data();
      frame->set_key("frame_id");
      frame->add_value("camera_depth_optical_frame");
      calibration.set_width(width);
      calibration.set_height(height);
      const double fx = width / (2*std::tan(depth.hfov/2));
      const double fy = height / (2*std::tan(depth.vfov/2));
      const double cx = (width-1)*.5, cy = (height-1)*.5;
      for (double k : {fx, 0., cx, 0., fy, cy, 0., 0., 1.})
        calibration.mutable_intrinsics()->add_k(k);
      for (double p : {fx, 0., cx, 0., 0., fy, cy, 0., 0., 0., 1., 0.})
        calibration.mutable_projection()->add_p(p);
      for (int i = 0; i < 9; ++i) calibration.add_rectification_matrix(i % 4 == 0);
      for (int i = 0; i < 5; ++i) calibration.mutable_distortion()->add_k(0.);
      std::cerr << "FLOW optical depth: " << width << "x" << height << " metres (32FC1)\n";
    }
    *image.mutable_header()->mutable_stamp() = cloud.header().stamp();
    *calibration.mutable_header() = image.header();
    image.set_data(depth.pixels.data(), depth.pixels.size()*sizeof(float));
    infoPublisher.Publish(calibration);
    imagePublisher.Publish(image);
  }

  gz::transport::Node node;
  bool render{false};
  DepthOutput depth;
  gz::msgs::Image image;
  gz::msgs::CameraInfo calibration;
  gz::transport::Node::Publisher imagePublisher, infoPublisher;
  gz::transport::Node::Publisher publisher;
  gz::msgs::PointCloudPacked cloud;
  gz::sim::Entity entity{gz::sim::kNullEntity};
  std::vector<gz::sim::components::RayInfo> rays;
  std::vector<gz::sim::components::RaycastResultInfo> batchHits;
  BatchCaster caster;
  bool timing{std::getenv("FLOW_CAMERA_TIMING") || std::getenv("FLOW_CPU_CAMERA_TIMING")};
  double syncTotal{0}, rayTotal{0}, syncMax{0}, rayMax{0};
  unsigned frames{0};
  std::chrono::steady_clock::duration period{}, next{};
  double near{}, far{};
  bool batch{false}, capture{false}, warned{false};
};
}  // namespace robot_gpu_camera

GZ_ADD_PLUGIN(robot_gpu_camera::GpuCamera, gz::sim::System,
  robot_gpu_camera::GpuCamera::ISystemConfigure,
  robot_gpu_camera::GpuCamera::ISystemPreUpdate,
  robot_gpu_camera::GpuCamera::ISystemPostUpdate)
