// iKalibr: Unified Targetless Spatiotemporal Calibration Framework
// Copyright 2024, the School of Geodesy and Geomatics (SGG), Wuhan University, China
// https://github.com/Unsigned-Long/iKalibr.git
//
// Author: Shuolong Chen (shlchen@whu.edu.cn)
// GitHub: https://github.com/Unsigned-Long
//  ORCID: 0000-0002-5283-9057
//
// Purpose: See .h/.hpp file.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// * Redistributions of source code must retain the above copyright notice,
//   this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above copyright notice,
//   this list of conditions and the following disclaimer in the documentation
//   and/or other materials provided with the distribution.
// * The names of its contributors can not be
//   used to endorse or promote products derived from this software without
//   specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#ifndef IKALIBR_CAMERA_DATA_LOADER_H
#define IKALIBR_CAMERA_DATA_LOADER_H

#include "sensor/camera.h"
#include "sensor/sensor_model.h"
#ifndef IKALIBR_ROS2
#include "rosbag/message_instance.h"
#endif
#include "util/enum_cast.hpp"
#ifndef IKALIBR_ROS2
#include "sensor_msgs/Image.h"
#else
// [ROS2 port, layer 3] deserialized-message unpack path for 'sensor_msgs/msg/CompressedImage'
#include "sensor_msgs/msg/compressed_image.hpp"
#include "util/status.hpp"
#endif

namespace {
bool IKALIBR_UNIQUE_NAME(_2_) = ns_ikalibr::_1_(__FILE__);
}

namespace ns_ikalibr {

class CameraDataLoader {
public:
    using Ptr = std::shared_ptr<CameraDataLoader>;

protected:
    CameraModelType _model;

public:
    explicit CameraDataLoader(CameraModelType model);

    #ifndef IKALIBR_ROS2
    virtual CameraFrame::Ptr UnpackFrame(const rosbag::MessageInstance &msgInstance) = 0;
    #else
    // [ROS2 port, layer 3] unpack a deserialized 'sensor_msgs/msg/CompressedImage'; the
    // loaders without a ROS2 implementation for this message type fall through to this
    // error (the raw 'sensor_msgs/msg/Image' unpack arrives with the message layer)
    virtual CameraFrame::Ptr UnpackFrame(const sensor_msgs::msg::CompressedImage::SharedPtr &msg) {
        throw Status(Status::WARNING,
                     "the camera data loader of the model '{}' is not ported to ROS2 (no unpack "
                     "for 'sensor_msgs/msg/CompressedImage')!",
                     EnumCast::enumToString(_model));
    }
    #endif

    static CameraDataLoader::Ptr GetLoader(const std::string &modelStr);

    [[nodiscard]] CameraModelType GetCameraModel() const;

    virtual ~CameraDataLoader() = default;

protected:
    template <class MsgType>
    void CheckMessage(
#ifndef IKALIBR_ROS2
        typename MsgType::ConstPtr msg
#else
        typename MsgType::SharedPtr msg
#endif
    ) {
        if (msg == nullptr) {
            throw std::runtime_error(
                "Wrong sensor model: '" + std::string(EnumCast::enumToString(GetCameraModel())) +
                "' for cameras! It's incompatible with the type of ros message to load in!");
        }
    }

#ifndef IKALIBR_ROS2 // [ROS2 port, layer 1] ROS1 msg type, replaced in layer 3
    static void RefineImgMsgWrongEncoding(const sensor_msgs::Image::Ptr &msg);
#endif
};

class SensorImageLoader : public CameraDataLoader {
public:
    using Ptr = std::shared_ptr<SensorImageLoader>;

public:
    explicit SensorImageLoader(CameraModelType model);

    static SensorImageLoader::Ptr Create(CameraModelType model);

    #ifndef IKALIBR_ROS2
    CameraFrame::Ptr UnpackFrame(const rosbag::MessageInstance &msgInstance) override;
    #endif
};

class SensorImageCompLoader : public CameraDataLoader {
public:
    using Ptr = std::shared_ptr<SensorImageCompLoader>;

public:
    explicit SensorImageCompLoader(CameraModelType model);

    static SensorImageCompLoader::Ptr Create(CameraModelType model);

    #ifndef IKALIBR_ROS2
    CameraFrame::Ptr UnpackFrame(const rosbag::MessageInstance &msgInstance) override;
    #else
    CameraFrame::Ptr UnpackFrame(const sensor_msgs::msg::CompressedImage::SharedPtr &msg) override;
    #endif
};
}  // namespace ns_ikalibr

#endif  // IKALIBR_CAMERA_DATA_LOADER_H
