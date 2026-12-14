// Fill out your copyright notice in the Description page of Project Settings.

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
#include "AirSimDataCollector4.generated.h"

enum class ELogKind3 : uint8
{
    IMU,
    GPS,
    GT_IMU,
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
class MYTESTPROJECT_API AAirSimDataCollector4 : public AActor
{

    GENERATED_BODY()


public:
    AAirSimDataCollector4();
    virtual void BeginPlay() override;
    virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

    // configuration properties
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AirSim Connection")
    FString RpcAddress = TEXT("127.0.0.1");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AirSim Connection")
    int32 RpcPort = 41451;


    // frequencies
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Sensor Frequencies")
    float ImuHz = 200.0f;  // for 200Hz IMU frequency

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Sensor Frequencies")
    float GpsHz = 10.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Sensor Frequencies")
    float GroundTruthHz = 10.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Sensor Frequencies")
    float CameraHz = 50.0f; // 30.0f; // 500.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Sensor Frequencies")
    float BarometerHz = 10.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Sensor Frequencies")
    float MagnetometerHz = 50.0f;

    // camera calibration parameters
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Camera Calibration")
    FString CameraModel = TEXT("Pinhole");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Camera Calibration")
    float Fx = 320.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Camera Calibration")
    float Fy = 320.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Camera Calibration")
    float Cx = 320.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Camera Calibration")
    float Cy = 240.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Camera Calibration")
    int32 ImageWidth = 512;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Camera Calibration")
    int32 ImageHeight = 512;

    // ========================================================================
    // DRONE PHYSICS
    // ========================================================================

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Kinematics Control")
    float TargetSpeed = 5.0f; // 15.0f; // 5.0f;  // Target velocity in m/s - REDUCED from 25.0 for testing (90 km/h was too fast)
    // REALISTIC PHYSICS: 15-30 m/s (54-108 km/h)
    // Higher values = more dynamic IMU data (more acceleration)
    // EXAMPLE: 25 m/s on 50m square = ~8 sec/side = ~32 sec total


    // ========================================================================
    // MOVEMENT PATTERN CONFIGURATION
    // ========================================================================
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Movement Pattern")
    int32 DroneMovementPattern = 2;  // Movement shape:
    // 1 = Figure-8 (smooth oscillating pattern)
    // 2 = Square (corners with constant velocity per side)

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Movement Pattern")
    float MovementSize = 25.0f; // 50.0f; // 10.0f; // 50.0f;  // Pattern dimensions in meters:
    // For Square: side length (50m square = 200m perimeter)
    // For Figure-8: amplitude of figure-8 curve (±50m in X/Y)

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Movement Pattern")
    float MovementDuration = 0.0f;  // [CALCULATED] Estimated time to complete pattern:
    // Calculated as: (4 * MovementSize) / TargetSpeed
    // EXAMPLE: (4 * 50m) / 25m/s = 8 seconds for square
    // EXAMPLE: Figure-8 ~10 seconds (uses ~1.57 * perimeter)


// Weather Control Settings
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weather Control")
    bool bEnableWeatherCycle = false;  // enable/disable automatic weather transitions

    // Time of Day Control
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Time of Day")
    FString TimeOfDayString = TEXT("2026-02-15 13:00:00");  // hour of the day (0-23, where 12 = noon, 0 = midnight)

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Time of Day")
    float CelestialClockSpeed = 1.0f; // 3600.0f;  // Speed multiplier for sun movement
    // 1.0 = real-time sun progression
    // 3600.0 = 1 real second = 1 hour simulation
    // Affects daylight/shadows for image training data

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Time of Day")
    bool bEnableTimeOfDay = true;  // enabling time of day control

private:
    // threads - Step-based simulation model
    std::thread ConnectionThread;
    std::thread SimulationThread;  // Master thread that drives simulation time
    std::thread WriterThread;
    std::thread ImageWriterThread;

    // atomic state flags
    std::atomic<bool> bRunSimulation{ false };
    std::atomic<bool> bRunWriter{ false };
    std::atomic<bool> bRunImageWriter{ false };
    std::atomic<bool> bShuttingDown{ false };


    // ========================================================================
    // SIMULATION TIMING MODEL
    // ========================================================================
    // This system uses DISCRETE STEP-BASED SIMULATION, not continuous time.
    // - Each simulation step: 1ms (SimulationTimeStep = 0.001)
    // - At 1ms intervals, the code: commands velocity → runs AirSim physics → captures IMU
    // - Real-time factor: ~1.0x (simulation runs at wall-clock speed)
    // - EXAMPLE: 8-second movement pattern = 8,000 simulation steps at 1ms each

    double SimulationTimeStep = 0.005; // 0.01; // 0.01; // 0.001; // 1ms per simulation iteration
    // At this rate: 1000 steps per second
    double SimulationTime = 0.0;  // Current simulation time (seconds)
    std::mutex SimTimeMutex;


    // Movement completion tracking
    bool bMovementCompleted = false;  // track when movement is done
    double CalculatedMovementDuration = 0.0;  // calculated from TargetSpeed and MovementSize


    // Drone starting position (set at takeoff)
    double StartingPosX = 0.0;
    double StartingPosY = 0.0;
    double StartingPosZ = 0.0;

    // ========================================================================
    // TIMESTAMP TRACKING - Use Integer Arithmetic for Precision
    // ========================================================================
    uint64_t SimulationStepCount = 0;  // Integer step counter (prevents float precision loss)
    static constexpr uint64_t STEP_NS = 5000000;  // 5ms = 5,000,000 ns (matches SimulationTimeStep)
    uint64_t LastImuTimestampNs = 0;  // Track for monotonicity validation
    int ImuMonotonicityViolations = 0;  // Count of non-monotonic timestamps

    // ========================================================================
    // QUEUE SIZES - Must be declared before QUEUE_WARNING_THRESHOLD
    // ========================================================================
    static constexpr size_t MAX_LOG_QUEUE_SIZE = 10000;
    static constexpr size_t MAX_IMAGE_QUEUE_SIZE = 100;

    // ========================================================================
    // QUEUE MONITORING - Detect Silent Data Loss
    // ========================================================================
    static constexpr size_t QUEUE_WARNING_THRESHOLD = (MAX_LOG_QUEUE_SIZE * 80) / 100;  // 80% full
    int QueueOverflowCount = 0;  // Count of dropped samples
    int QueueHighWaterWarnings = 0;  // Count of near-full warnings

    // Current drone state from AirSim
    //double CurrentVelX = 0.0;  // Current velocity in X direction (m/s)
    //double CurrentVelY = 0.0;  // Current velocity in Y direction (m/s)
    //double CurrentVelZ = 0.0;  // Current velocity in Z direction (m/s)

    // Ground truth position from AirSim (for validation)
    double GroundTruthPosX = 0.0;
    double GroundTruthPosY = 0.0;
    double GroundTruthPosZ = 0.0;

    double PrevGroundTruthPosX = 0.0;
    double PrevGroundTruthPosY = 0.0;
    double PrevGroundTruthPosZ = 0.0;

    // Weather State Tracking
    enum class EWeatherState : uint8
    {
        Fog,
        Rain,
        Snow,
        Leaves,
        Complete
    };
    EWeatherState CurrentWeatherState = EWeatherState::Fog;
    double WeatherStateStartTime = 0.0;
    double CurrentWeatherIntensity = 0.0;  // 0.0 to 1.0 for smooth transitions
    int CurrentSquareSegment = 0;  // for tracking which side of square we're on (0-3)


    // RPC Client - Single client for step-based mode (no threading conflicts)
    std::unique_ptr<msr::airlib::MultirotorRpcLibClient> AirSimClient;

    // logging queues and synchronization
    std::queue<FLogItem3> LogQueue;
    std::mutex LogQueueMutex;
    std::condition_variable LogQueueCv;

    std::queue<FImageItem3> ImageQueue;
    std::mutex ImageQueueMutex;
    std::condition_variable ImageQueueCv;

    // file paths
    FString SessionDir;
    FString ImageDir;

    // file streams
    std::unique_ptr<std::ofstream> ImuFile;
    std::unique_ptr<std::ofstream> GpsFile;
    std::unique_ptr<std::ofstream> GtImuFile;
    std::unique_ptr<std::ofstream> TimesFile;
    std::unique_ptr<std::ofstream> BarometerFile;
    std::unique_ptr<std::ofstream> MagnetometerFile;

    // worker functions
    void SimulationWorker();  // Master simulation loop with perfect timing
    void WriterWorker();
    void ImageWriterWorker();


    // ========================================================================
    // POSITION-BASED WAYPOINT NAVIGATION
    // ========================================================================
    // Generate smooth circular waypoints for continuous path following
    std::vector<msr::airlib::Vector3r> GenerateCircleWaypoints(double center_x, double center_y, double center_z, 
                                                                 double radius, int num_waypoints);

    // Calculate 4 corner waypoints for square movement pattern
    void CalculateSquareWaypoints();

    // Send position command to drone (professional waypoint following)
    void MoveToNextWaypoint();

    // Check if drone has reached current waypoint
    bool HasReachedWaypoint(double tolerance_meters = 2.0);

    // Get current ground truth state from AirSim
    void UpdateGroundTruthState();


    // sensor capture functions (called at precise intervals)
    void CaptureIMU(uint64_t timestamp_ns);
    void CaptureGPS(uint64_t timestamp_ns);
    void CaptureGroundTruth(uint64_t timestamp_ns);
    void CaptureImage(uint64_t timestamp_ns);
    void CaptureBarometer(uint64_t timestamp_ns);
    void CaptureMagnetometer(uint64_t timestamp_ns);


    // weather control functions
    void UpdateWeatherSystem();
    void SetWeatherParameters(float fog, float rain, float snow, float leaves, float roadLeaves);
    void SetTimeOfDay();


    // helper functions
    bool EnsureDir(const FString& Path) const;
    FString MakeSessionDir() const;
    void OpenFiles();
    void CloseFiles();
    void CreateCalibrationFiles();
    void CreateCameraImuConfigFile();
    void CreateImuSettingsFile();
    bool JoinThreadWithTimeout(std::thread& thread, const TCHAR* Name, int TimeoutSec);
    bool WriteImageFile(const FString& FilePath, const std::vector<uint8_t>& ImageData);
};


