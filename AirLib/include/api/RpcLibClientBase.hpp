// Copyright (c) Microsoft Corporation. All rights reserved.
// Licensed under the MIT License.

#ifndef air_RpcLibClientBase_hpp
#define air_RpcLibClientBase_hpp

#include "common/Common.hpp"
#include "common/CommonStructs.hpp"
#include "common/ImageCaptureBase.hpp"
#include "sensors/imu/ImuBase.hpp"
#include "sensors/barometer/BarometerBase.hpp"
#include "sensors/magnetometer/MagnetometerBase.hpp"
#include "sensors/gps/GpsBase.hpp"
#include "sensors/distance/DistanceBase.hpp"
#include "physics/Kinematics.hpp"
#include "physics/Environment.hpp"
#include "api/WorldSimApiBase.hpp"

namespace msr
{
namespace airlib
{

    //common methods for RCP clients of different vehicles
    class RpcLibClientBase
    {
    public:
        enum class ConnectionState : uint
        {
            Initial = 0,
            Connected,
            Disconnected,
            Reset,
            Unknown
        };

    public:
        RpcLibClientBase(const string& ip_address = "localhost", uint16_t port = RpcLibPort, float timeout_sec = 60);
        virtual ~RpcLibClientBase(); //required for pimpl

        void confirmConnection();
        void reset();

        ConnectionState getConnectionState();
        bool ping();
        int getClientVersion() const;
        int getServerVersion() const;
        int getMinRequiredServerVersion() const;
        int getMinRequiredClientVersion() const;

        bool simIsPaused() const;
        void simPause(bool is_paused);
        void simContinueForTime(double seconds);
        void simContinueForFrames(uint32_t frames);

        void simSetTimeOfDay(bool is_enabled, const string& start_datetime = "", bool is_start_datetime_dst = false,
                             float celestial_clock_speed = 1, float update_interval_secs = 60, bool move_sun = true);

        void simEnableWeather(bool enable);
        void simSetWeatherParameter(WorldSimApiBase::WeatherParameter param, float val);

        vector<string> simListSceneObjects(const string& name_regex = string(".*")) const;
        Pose simGetObjectPose(const std::string& object_name) const;
        bool simLoadLevel(const string& level_name);
        Vector3r simGetObjectScale(const std::string& object_name) const;
        bool simSetObjectPose(const std::string& object_name, const Pose& pose, bool teleport = true);
        bool simSetObjectScale(const std::string& object_name, const Vector3r& scale);
        std::string simSpawnObject(const std::string& object_name, const std::string& load_component, const Pose& pose,
                                   const Vector3r& scale, bool physics_enabled);
        bool simDestroyObject(const std::string& object_name);

        //task management APIs
        void cancelLastTask(const std::string& vehicle_name = "");
        virtual RpcLibClientBase* waitOnLastTask(bool* task_result = nullptr, float timeout_sec = Utils::nan<float>());

        bool simSetSegmentationObjectID(const std::string& mesh_name, int object_id, bool is_name_regex = false);
        int simGetSegmentationObjectID(const std::string& mesh_name) const;
        void simPrintLogMessage(const std::string& message, std::string message_param = "", unsigned char severity = 0);

        void simAddDetectionFilterMeshName(const std::string& camera_name, ImageCaptureBase::ImageType type, const std::string& mesh_name, const std::string& vehicle_name = "", bool external = false);
        void simSetDetectionFilterRadius(const std::string& camera_name, ImageCaptureBase::ImageType type, const float radius_cm, const std::string& vehicle_name = "", bool external = false);
        void simClearDetectionMeshNames(const std::string& camera_name, ImageCaptureBase::ImageType type, const std::string& vehicle_name = "", bool external = false);
        vector<DetectionInfo> simGetDetections(const std::string& camera_name, ImageCaptureBase::ImageType image_type, const std::string& vehicle_name = "", bool external = false);

        void simFlushPersistentMarkers();
        void simPlotPoints(const vector<Vector3r>& points, const vector<float>& color_rgba, float size, float duration, bool is_persistent);
        void simPlotLineStrip(const vector<Vector3r>& points, const vector<float>& color_rgba, float thickness, float duration, bool is_persistent);
        void simPlotLineList(const vector<Vector3r>& points, const vector<float>& color_rgba, float thickness, float duration, bool is_persistent);
        void simPlotArrows(const vector<Vector3r>& points_start, const vector<Vector3r>& points_end, const vector<float>& color_rgba, float thickness, float arrow_size, float duration, bool is_persistent);
        void simPlotStrings(const vector<std::string>& strings, const vector<Vector3r>& positions, float scale, const vector<float>& color_rgba, float duration);
        void simPlotTransforms(const vector<Pose>& poses, float scale, float thickness, float duration, bool is_persistent);
        void simPlotTransformsWithNames(const vector<Pose>& poses, const vector<std::string>& names, float tf_scale, float tf_thickness, float text_scale, const vector<float>& text_color_rgba, float duration);

        bool armDisarm(bool arm, const std::string& vehicle_name = "");
        bool isApiControlEnabled(const std::string& vehicle_name = "") const;
        void enableApiControl(bool is_enabled, const std::string& vehicle_name = "");

        msr::airlib::GeoPoint getHomeGeoPoint(const std::string& vehicle_name = "") const;

        bool simRunConsoleCommand(const std::string& command);

        // sensor APIs
        msr::airlib::LidarData getLidarData(const std::string& lidar_name = "", const std::string& vehicle_name = "") const;
        msr::airlib::ImuBase::Output getImuData(const std::string& imu_name = "", const std::string& vehicle_name = "") const;
        msr::airlib::BarometerBase::Output getBarometerData(const std::string& barometer_name = "", const std::string& vehicle_name = "") const;
        msr::airlib::MagnetometerBase::Output getMagnetometerData(const std::string& magnetometer_name = "", const std::string& vehicle_name = "") const;
        msr::airlib::GpsBase::Output getGpsData(const std::string& gps_name = "", const std::string& vehicle_name = "") const;
        msr::airlib::DistanceSensorData getDistanceSensorData(const std::string& distance_sensor_name = "", const std::string& vehicle_name = "") const;

        Pose simGetVehiclePose(const std::string& vehicle_name = "") const;
        void simSetVehiclePose(const Pose& pose, bool ignore_collision, const std::string& vehicle_name = "");
        void simSetTraceLine(const std::vector<float>& color_rgba, float thickness = 3.0f, const std::string& vehicle_name = "");

        vector<ImageCaptureBase::ImageResponse> simGetImages(vector<ImageCaptureBase::ImageRequest> request, const std::string& vehicle_name = "", bool external = false);
        vector<uint8_t> simGetImage(const std::string& camera_name, ImageCaptureBase::ImageType type, const std::string& vehicle_name = "", bool external = false);

        //CinemAirSim
        std::vector<std::string> simGetPresetLensSettings(const std::string& camera_name, const std::string& vehicle_name = "", bool external = false);
        std::string simGetLensSettings(const std::string& camera_name, const std::string& vehicle_name = "", bool external = false);
        void simSetPresetLensSettings(const std::string& preset_lens_settings, const std::string& camera_name, const std::string& vehicle_name = "", bool external = false);
        std::vector<std::string> simGetPresetFilmbackSettings(const std::string& camera_name, const std::string& vehicle_name = "", bool external = false);
        void simSetPresetFilmbackSettings(const std::string& preset_filmback_settings, const std::string& camera_name, const std::string& vehicle_name = "", bool external = false);
        std::string simGetFilmbackSettings(const std::string& camera_name, const std::string& vehicle_name = "", bool external = false);
        float simSetFilmbackSettings(const float sensor_width, const float sensor_heigth, const std::string& camera_name, const std::string& vehicle_name = "", bool external = false);
        float simGetFocalLength(const std::string& camera_name, const std::string& vehicle_name = "", bool external = false);
        void simSetFocalLength(float focal_length, const std::string& camera_name, const std::string& vehicle_name = "", bool external = false);
        void simEnableManualFocus(const bool enable, const std::string& camera_name, const std::string& vehicle_name = "", bool external = false);
        float simGetFocusDistance(const std::string& camera_name, const std::string& vehicle_name = "", bool external = false);
        void simSetFocusDistance(float focus_distance, const std::string& camera_name, const std::string& vehicle_name = "", bool external = false);
        float simGetFocusAperture(const std::string& camera_name, const std::string& vehicle_name = "", bool external = false);
        void simSetFocusAperture(const float focus_aperture, const std::string& camera_name, const std::string& vehicle_name = "", bool external = false);
        void simEnableFocusPlane(const bool enable, const std::string& camera_name, const std::string& vehicle_name = "", bool external = false);
        std::string simGetCurrentFieldOfView(const std::string& camera_name, const std::string& vehicle_name = "", bool external = false);
        //end CinemAirSim
        bool simTestLineOfSightToPoint(const msr::airlib::GeoPoint& point, const std::string& vehicle_name = "");
        bool simTestLineOfSightBetweenPoints(const msr::airlib::GeoPoint& point1, const msr::airlib::GeoPoint& point2);
        vector<msr::airlib::GeoPoint> simGetWorldExtents();

        vector<MeshPositionVertexBuffersResponse> simGetMeshPositionVertexBuffers();
        bool simAddVehicle(const std::string& vehicle_name, const std::string& vehicle_type, const Pose& pose, const std::string& pawn_path = "");

        CollisionInfo simGetCollisionInfo(const std::string& vehicle_name = "") const;
  
        /* D435 Camera */
        ROSCameraInfo simGetROSCameraInfo(const std::string& camera_name, const std::string& vehicle_name, ImageCaptureBase::ImageType type, bool external = false) const;
        Pose simGetCameraExtrinsics(const std::string& camera_name, const std::string& vehicle_name, ImageCaptureBase::ImageType source_type, ImageCaptureBase::ImageType target_type, bool external = false) const;
        /* D435 Camera End */
        
        CameraInfo simGetCameraInfo(const std::string& camera_name, const std::string& vehicle_name = "", bool external = false) const;
        void simSetDistortionParam(const std::string& camera_name, const std::string& param_name, float value, const std::string& vehicle_name = "", bool external = false);
        std::vector<float> simGetDistortionParams(const std::string& camera_name, const std::string& vehicle_name = "", bool external = false);
        void simSetCameraPose(const std::string& camera_name, const Pose& pose, const std::string& vehicle_name = "", bool external = false);
        void simSetCameraFov(const std::string& camera_name, float fov_degrees, const std::string& vehicle_name = "", bool external = false);

        bool simCreateVoxelGrid(const Vector3r& position, const int& x_size, const int& y_size, const int& z_size, const float& res, const std::string& output_file);
        msr::airlib::Kinematics::State simGetGroundTruthKinematics(const std::string& vehicle_name = "") const;
        void simSetKinematics(const Kinematics::State& state, bool ignore_collision, const std::string& vehicle_name = "");
        msr::airlib::Environment::State simGetGroundTruthEnvironment(const std::string& vehicle_name = "") const;
        std::vector<std::string> simSwapTextures(const std::string& tags, int tex_id = 0, int component_id = 0, int material_id = 0);
        bool simSetObjectMaterial(const std::string& object_name, const std::string& material_name, const int component_id = 0);
        bool simSetObjectMaterialFromTexture(const std::string& object_name, const std::string& texture_path, const int component_id = 0);

        // Recording APIs
        void startRecording();
        void stopRecording();
        bool isRecording();

        void simUpdateLocalPositionData(const std::string vehicle_name = "",float locX=0.0f,float locY=0.0f,float locZ=0.0f,int64_t timeStamp=0,int opFlag=8,std::string pointName="");
        void simUpdateLocalRotationData(const std::string vehicle_name = "",float quatW=0.0f,float quatX=0.0f,float quatY=0.0f,float quatZ=0.0f,int64_t timeStamp=0,std::string pointName="");
        void simUpdateLocalDefaultVelocityData(const std::string vehicle_name = "",float velocity=0.0f,std::string pointName="");
        void simUpdateLocalDetectTargetNumData(const std::string vehicle_name = "",const std::string jsonData = "",std::string pointName="");
        void simUpdateLocalTargetDistanceData(const std::string vehicle_name = "",float targetDistance=0.0f,float targetPosX=0.0f,float targetPosY=0.0f,float targetPosZ=0.0f,int targetType=0,bool bIsDynamic=false,std::string pointName="");
        void simUpdateLocalDetectTargetPreData(const std::string vehicle_name = "",float targetPosX=0.0f,float targetPosY=0.0f,float targetPosZ=0.0f,int targetType=0,std::string pointName="");
        void simUpdateLocalCheckNaviData(const std::string vehicle_name = "",bool bIsInNoiseAreaByRos=false,std::string pointName="");

        void simUploadCustomData(const std::string vehicle_name = "", const std::string dataStr = "");
        
        void simFireNavMissile(const std::string vehicle_name = "",float targetLocX=0.0f,float targetLocY=0.0f,float targetLocZ=0.0f,bool bIsRemoteAttack=false);
        
        void simSetWind(const Vector3r& wind) const;
        void simSetExtForce(const Vector3r& ext_force) const;

        vector<string> listVehicles();

        std::string getSettingsString() const;

        std::vector<std::string> simListAssets() const;

    protected:
        void* getClient();
        const void* getClient() const;

    private:
        struct impl;
        std::unique_ptr<impl> pimpl_;
    };
}
} //namespace

#endif
