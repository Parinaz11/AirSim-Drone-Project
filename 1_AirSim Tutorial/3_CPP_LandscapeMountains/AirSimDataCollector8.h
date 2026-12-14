// AirSimDataCollector8.h
// VIO dataset collector for AirSim (UE 4.27): forward camera, noisy IMU + noise-free "GT" IMU,
// GPS, barometer, ground-truth pose. ~60 s flight at 40 m altitude with varying speed,
// gentle left/right turns and gentle climbs/descents (so all axes see real accelerations).

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include <thread>
#include <atomic>
#include <queue>
#include <mutex>
#include <condition_variable>
#include <fstream>
#include <memory>
#include <string>
#include <vector>
#include "AirLib/include/vehicles/multirotor/api/MultirotorRpcLibClient.hpp"
#include "AirLib/include/common/ImageCaptureBase.hpp"
#include "HAL/PlatformFilemanager.h"
#include "AirSimDataCollector8.generated.h"

enum class ELogKind3 : uint8
{
    IMU,
    GPS,
    GT_IMU,      // noise-free IMU, same format as imu.txt
    GT_POSE,     // ground-truth pose (TUM style)
    TIMES,
    BAROMETER,
    MAGNETOMETER,
    STOP
};

struct FLogItem3
{
    ELogKind3 Kind = ELogKind3::STOP;
    std::string Line;

    FLogItem3() = default;
    FLogItem3(ELogKind3 InKind) : Kind(InKind) {}
};

struct FImageItem3
{
    std::vector<uint8_t> ImageBytes;
    std::string ImageFilename;
    uint64_t timestamp_ns = 0;
    bool IsStop = false;

    FImageItem3() = default;
};


UCLASS()
class MYTESTPROJECT_API AAirSimDataCollector8 : public AActor
{
    GENERATED_BODY()

public:
    AAirSimDataCollector8();
    virtual void BeginPlay() override;
    virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

    // ------------------------------------------------------------------------
    // Connection / names (must match settings.json)
    // ------------------------------------------------------------------------
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AirSim Connection")
    FString RpcAddress = TEXT("127.0.0.1");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AirSim Connection")
    int32 RpcPort = 41451;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AirSim Connection")
    FString VehicleName = TEXT("Drone");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AirSim Connection")
    FString CameraName = TEXT("front");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AirSim Connection")
    FString ImuName = TEXT("Imu");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AirSim Connection")
    FString GtImuName = TEXT("ImuGT");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AirSim Connection")
    FString GpsName = TEXT("Gps");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AirSim Connection")
    FString BarometerName = TEXT("Barometer");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AirSim Connection")
    FString MagnetometerName = TEXT("Magnetometer");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Output")
    FString OutputBaseDir = TEXT("D:/AirSim_Data");

    // ------------------------------------------------------------------------
    // Timing. Everything runs on ONE integer step clock of BaseRateHz.
    // Every sensor rate must divide BaseRateHz (300 -> 300/150/100/60/50/30/20/10 ...).
    // ------------------------------------------------------------------------
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Sensor Frequencies")
    int32 BaseRateHz = 300;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Sensor Frequencies")
    float ImuHz = 300.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Sensor Frequencies")
    float CameraHz = 30.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Sensor Frequencies")
    float GpsHz = 10.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Sensor Frequencies")
    float GroundTruthHz = 30.0f;   // ground-truth pose (30 Hz = same instants as the images)

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Sensor Frequencies")
    float BarometerHz = 10.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Sensor Frequencies")
    float MagnetometerHz = 50.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Sensor Frequencies")
    bool bLogMagnetometer = false;

    // ------------------------------------------------------------------------
    // Camera (must match settings.json)
    // ------------------------------------------------------------------------
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Camera Calibration")
    int32 ImageWidth = 512;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Camera Calibration")
    int32 ImageHeight = 512;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Camera Calibration")
    float CameraFovDeg = 90.0f;

    // Camera position in the body (FRD) frame, metres. Forward-looking camera, no rotation.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Camera Calibration")
    float CameraOffsetX = 0.30f;

    // ------------------------------------------------------------------------
    // IMU noise model - MUST equal the "Imu" sensor values in settings.json.
    // Only used to write imu_settings.yaml (AirSim units in brackets).
    // ------------------------------------------------------------------------
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "IMU Noise (for imu_settings.yaml)")
    float ImuAngularRandomWalk = 0.30f;     // [deg/sqrt(hr)]

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "IMU Noise (for imu_settings.yaml)")
    float ImuGyroBiasStability = 4.6f;      // [deg/hr]

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "IMU Noise (for imu_settings.yaml)")
    float ImuGyroBiasTau = 500.0f;          // [s]

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "IMU Noise (for imu_settings.yaml)")
    float ImuVelocityRandomWalk = 0.24f;    // [mg/sqrt(Hz)]

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "IMU Noise (for imu_settings.yaml)")
    float ImuAccelBiasStability = 36.0f;    // [ug]

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "IMU Noise (for imu_settings.yaml)")
    float ImuAccelBiasTau = 800.0f;         // [s]

    // ------------------------------------------------------------------------
    // Flight profile
    // ------------------------------------------------------------------------
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight")
    float TargetAltitude = 40.0f;           // [m] above the take-off point

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight")
    float ClimbSpeed = 3.0f;                // [m/s] initial climb

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight")
    float DatasetDurationSec = 60.0f;       // recorded duration (60 s * 30 fps = 1800 images)

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight")
    float RampTimeSec = 4.0f;               // smooth start from hover

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight")
    float ControlHz = 30.0f;                // rate of velocity/yaw-rate commands

    // ---- TRAJECTORY SELECTOR -------------------------------------------------
    // 1 = S-curve in x-y (smooth move to the right, then straightening) + staircase climb (rise, plateau, rise, plateau)
    // 2 = "bent figure 8": a rounded-square loop in a TILTED plane (z changes), then a rounded-square loop at constant z
    // 3 = tilted ellipse (z changes smoothly, non-uniformly)
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight", meta = (ClampMin = "1", ClampMax = "3"))
    int32 Trajectory = 3; // 2; // 1;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight")
    float PathScale = 1.0f;          // scales all horizontal path sizes (and therefore speed)

    // 0 = camera heading never changes, 1 = heading follows the direction of travel.
    // Used for trajectories 2 and 3 (loops); small value = very little rotation, mostly translation. Traj 1 always follows.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight")
    float YawFollowGain = 0.4f;

    // speed modulation (acceleration / braking): speed varies by +-SpeedModDepth around its nominal value
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight")
    float SpeedModDepth = 0.30f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight")
    float SpeedModPeriod = 9.0f;

    // ------------------------------------------------------------------------
    // Time of day
    // ------------------------------------------------------------------------
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Time of Day")
    bool bEnableTimeOfDay = true;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Time of Day")
    FString TimeOfDayString = TEXT("2026-02-15 13:00:00");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Time of Day")
    float CelestialClockSpeed = 1.0f;

private:
    // threads
    std::thread SimulationThread;      // connects, flies, samples all sensors
    std::thread WriterThread;
    std::thread ImageWriterThread;

    std::atomic<bool> bRunSimulation{ false };
    std::atomic<bool> bShuttingDown{ false };
    std::atomic<bool> bStopSent{ false };
    std::atomic<bool> bSimThreadDone{ false };
    std::atomic<bool> bWriterDone{ false };
    std::atomic<bool> bImageWriterDone{ false };

    // queues (producers BLOCK when full -> no sample is ever dropped)
    static constexpr size_t MAX_LOG_QUEUE_SIZE = 20000;
    static constexpr size_t MAX_IMAGE_QUEUE_SIZE = 64;

    std::queue<FLogItem3> LogQueue;
    std::mutex LogQueueMutex;
    std::condition_variable LogQueueCv;        // "item available"
    std::condition_variable LogQueueSpaceCv;   // "space available"

    std::queue<FImageItem3> ImageQueue;
    std::mutex ImageQueueMutex;
    std::condition_variable ImageQueueCv;
    std::condition_variable ImageQueueSpaceCv;

    // AirSim
    std::unique_ptr<msr::airlib::MultirotorRpcLibClient> AirSimClient;
    std::string VehicleNameStd, CameraNameStd, ImuNameStd, GtImuNameStd, GpsNameStd, BaroNameStd, MagNameStd;

    // paths / files
    FString SessionDir;
    FString ImageDir;
    std::unique_ptr<std::ofstream> ImuFile;
    std::unique_ptr<std::ofstream> GpsFile;
    std::unique_ptr<std::ofstream> GtImuFile;
    std::unique_ptr<std::ofstream> GtPoseFile;
    std::unique_ptr<std::ofstream> TimesFile;
    std::unique_ptr<std::ofstream> BarometerFile;
    std::unique_ptr<std::ofstream> MagnetometerFile;

    // sampling state
    uint64_t LastImuTimestampNs = 0;
    uint64_t LastGpsTimestampNs = 0;
    uint64_t LastBaroTimestampNs = 0;
    uint64_t LastMagTimestampNs = 0;
    uint64_t CurrentStampNs = 0;           // newest IMU timestamp (sim clock), used for GT pose / GT IMU
    double   AccelSign = 1.0;              // -1 if AirSim reports accel with the wrong sign (detected at hover)
    bool     bGtImuFromKinematics = false; // fallback if the "ImuGT" sensor is not available
    bool     bGtImuWarned = false;
    bool     bGpsWarned = false;
    bool     bBaroWarned = false;
    bool     bMagWarned = false;
    uint64_t ImuWritten = 0;
    uint64_t ImuDuplicates = 0;
    uint64_t ImagesCaptured = 0;
    uint64_t GpsWritten = 0;
    uint64_t BaroWritten = 0;
    uint64_t GtPoseWritten = 0;

    // flight controller state
    double PsiStart = 0.0; // heading at recording start [rad]
    double XStart = 0.0, YStart = 0.0, ZStart = 0.0;   // NED start position [m]
    bool   bCtrlInit = false;
    double PathHeadingUnwrapped = 0.0, PathHeadingRawPrev = 0.0, PrevPsiDes = 0.0;

    // workers
    void SimulationWorker();
    void WriterWorker();
    void ImageWriterWorker();

    // flight phases
    bool ConnectAndPrepare();
    bool TakeOffAndClimb();
    bool StabilizeAndCalibrateGravitySign();
    void RunRecording();
    void SendControl(double TimeSinceStart, double CtrlDt);
    double WarpedPhase(double T) const;
    void TrajectoryLocal(double T, double& X, double& Y, double& H) const;   // x fwd, y right, h up (relative to start)
    bool StepSim(double Seconds);

    // sensor capture (one call per due sample)
    bool CaptureIMU();
    void CaptureGtImu(uint64_t TimestampNs);
    void CaptureGPS();
    void CaptureGroundTruthPose(uint64_t TimestampNs);
    void CaptureImage();
    void CaptureBarometer();
    void CaptureMagnetometer();

    // queue helpers
    void PushLog(ELogKind3 Kind, const char* Data, int Len);
    void SendStopSignals();

    // files
    bool EnsureDir(const FString& Path) const;
    FString MakeSessionDir() const;
    void OpenFiles();
    void FlushFiles();
    void CloseFiles();
    void CreateCalibrationFiles();
    void CreateCameraImuConfigFile();
    void CreateImuSettingsFile();
    void CreateParametersFile();
    void CopyAirSimSettingsJson();
    bool WriteImageFile(const FString& FilePath, const std::vector<uint8_t>& ImageData);
    bool JoinThreadWithTimeout(std::thread& Thread, const std::atomic<bool>& DoneFlag, const TCHAR* Name, int TimeoutSec);
};
