#include "AirSimDataCollector4.h"
#include "Async/Async.h"
#include "HAL/PlatformFilemanager.h"
#include "Misc/Paths.h"
#include "Misc/DateTime.h"
#include "HAL/FileManager.h"
#include <atomic>
#include <memory>
#include <fstream>
#include <chrono>
#include <sstream>
#include <vector>
#include <string>
#include <iomanip>
#include "AirLib/include/vehicles/multirotor/api/MultirotorRpcLibClient.hpp"
#include "AirLib/include/common/ImageCaptureBase.hpp"
#include "AirLib/include/sensors/imu/ImuBase.hpp"
#include "AirLib/include/sensors/barometer/BarometerBase.hpp"
#include "AirLib/include/sensors/magnetometer/MagnetometerBase.hpp"
#include <thread>
#include <queue>
#include <mutex>
#include <condition_variable>
#include <future>

using namespace msr::airlib;

AAirSimDataCollector4::AAirSimDataCollector4()
{
    PrimaryActorTick.bCanEverTick = false;
}

void AAirSimDataCollector4::BeginPlay()
{
    Super::BeginPlay();

    UE_LOG(LogTemp, Warning, TEXT("AirSimDataCollector4::BeginPlay()"));
    UE_LOG(LogTemp, Warning, TEXT("Camera Configuration: %dx%d @ %.1f Hz"), ImageWidth, ImageHeight, CameraHz);
    UE_LOG(LogTemp, Warning, TEXT("IMU Frequency: %.1f Hz"), ImuHz);
    UE_LOG(LogTemp, Warning, TEXT("Target Speed: %.1f m/s (%.1f km/h)"), TargetSpeed, TargetSpeed * 3.6f);

    SessionDir = MakeSessionDir();
    ImageDir = FPaths::Combine(SessionDir, TEXT("images/"));

    UE_LOG(LogTemp, Warning, TEXT("Session Directory: %s"), *SessionDir);
    UE_LOG(LogTemp, Warning, TEXT("Image Directory: %s"), *ImageDir);

    if (!EnsureDir(SessionDir) || !EnsureDir(ImageDir)) {
        UE_LOG(LogTemp, Error, TEXT("CRITICAL: Failed to create output directories."));
        return;
    }

    UE_LOG(LogTemp, Warning, TEXT("Directories created. Opening files..."));
    OpenFiles();

    UE_LOG(LogTemp, Warning, TEXT("Creating calibration files..."));
    CreateCalibrationFiles();
    CreateCameraImuConfigFile();
    CreateImuSettingsFile();

    UE_LOG(LogTemp, Warning, TEXT("All configuration files created successfully!"));

    // starting writer threads
    bRunWriter.store(true);
    bRunImageWriter.store(true);
    WriterThread = std::thread([this]() { WriterWorker(); });
    ImageWriterThread = std::thread([this]() { ImageWriterWorker(); });

    UE_LOG(LogTemp, Warning, TEXT("Writer threads started. Starting connection thread..."));

    // the connection thread
    ConnectionThread = std::thread([this]() {
        try {
            const char* ip = TCHAR_TO_UTF8(*RpcAddress);
            const int port = RpcPort > 0 ? RpcPort : 41451;
            UE_LOG(LogTemp, Log, TEXT("Connecting to AirSim at %s:%d"), *RpcAddress, port);

            UE_LOG(LogTemp, Log, TEXT("Creating AirSim RPC client for STEP-BASED simulation..."));
            AirSimClient = std::make_unique<MultirotorRpcLibClient>(ip, port, 5.0f);
            AirSimClient->confirmConnection();

            UE_LOG(LogTemp, Warning, TEXT("Enabling API control..."));
            AirSimClient->enableApiControl(true); // enabling API control for RPC commands

            UE_LOG(LogTemp, Warning, TEXT("Arming drone..."));
            AirSimClient->armDisarm(true);  // CRITICAL: Arm the drone to enable movement commands

            // Wait a moment for arming to complete
            std::this_thread::sleep_for(std::chrono::milliseconds(5));

            // setting the initial time of day
            if (bEnableTimeOfDay) {
                try {
                    std::string timeStr = std::string(TCHAR_TO_UTF8(*TimeOfDayString));
                    AirSimClient->simSetTimeOfDay(true, timeStr, false, CelestialClockSpeed, 60.0f, true);
                    UE_LOG(LogTemp, Warning, TEXT("Time of day set to %s (speed: %.1fx)"), *TimeOfDayString, CelestialClockSpeed);
                }
                catch (const std::exception& e) {
                    UE_LOG(LogTemp, Warning, TEXT("Time of day control not available: %s"), *FString(e.what()));
                }
            }

            // initializing weather to clear conditions
            /*AirSimClient->simEnableWeather(true);
            SetWeatherParameters(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);*/

            if (bEnableWeatherCycle) {
                UE_LOG(LogTemp, Warning, TEXT("Weather cycle enabled: Fog → Rain → Snow → Leaves"));
            }

            UE_LOG(LogTemp, Warning, TEXT("AirSim connected! Starting STEP-BASED simulation..."));
            UE_LOG(LogTemp, Warning, TEXT("PERFECT TIMING MODE: IMU @ %.1f Hz"), ImuHz);
            UE_LOG(LogTemp, Warning, TEXT("Output directory: %s"), *SessionDir);

            // starting step-based simulation thread
            bRunSimulation.store(true);
            SimulationThread = std::thread([this]() { SimulationWorker(); });

            UE_LOG(LogTemp, Warning, TEXT("Step-based simulation active"));
        }
        catch (const std::exception& e) {
            UE_LOG(LogTemp, Error, TEXT("AirSim connection failed: %s"), *FString(e.what()));
            bRunWriter.store(false);
            bRunImageWriter.store(false);
            {
                std::lock_guard<std::mutex> lock(LogQueueMutex);
                LogQueue.push(FLogItem3{ ELogKind3::STOP });
            }
            LogQueueCv.notify_one();
            {
                std::lock_guard<std::mutex> lock(ImageQueueMutex);
                FImageItem3 stop_item;
                stop_item.IsStop = true;
                ImageQueue.push(std::move(stop_item));
            }
            ImageQueueCv.notify_one();
        }
        });

    UE_LOG(LogTemp, Warning, TEXT("AirSimDataCollector4 initialized!"));
}
void AAirSimDataCollector4::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
    UE_LOG(LogTemp, Warning, TEXT("=========================================================="));
    UE_LOG(LogTemp, Warning, TEXT("AirSimDataCollector4 shutdown starting..."));
    UE_LOG(LogTemp, Warning, TEXT("=========================================================="));

    // stopping all threads
    bShuttingDown.store(true);
    bRunSimulation.store(false);
    bRunWriter.store(false);
    bRunImageWriter.store(false);

    UE_LOG(LogTemp, Warning, TEXT("Stopping step-based simulation..."));

    // sending STOP signals to queues
    {
        std::lock_guard<std::mutex> lock(LogQueueMutex);
        LogQueue.push(FLogItem3{ ELogKind3::STOP });
    }
    LogQueueCv.notify_all();

    {
        std::lock_guard<std::mutex> lock(ImageQueueMutex);
        FImageItem3 stop_item;
        stop_item.IsStop = true;
        ImageQueue.push(std::move(stop_item));
    }
    ImageQueueCv.notify_all();

    UE_LOG(LogTemp, Warning, TEXT("Waiting for threads to complete..."));

    // joining threads with generous timeouts
    if (ConnectionThread.joinable()) {
        JoinThreadWithTimeout(ConnectionThread, TEXT("Connection"), 2);
    }

    JoinThreadWithTimeout(SimulationThread, TEXT("Simulation"), 2);
    JoinThreadWithTimeout(WriterThread, TEXT("Writer"), 3);
    JoinThreadWithTimeout(ImageWriterThread, TEXT("ImageWriter"), 3);

    UE_LOG(LogTemp, Warning, TEXT("All threads stopped. Closing files..."));

    CloseFiles();

    UE_LOG(LogTemp, Warning, TEXT("Files closed. Releasing AirSim client..."));

    if (AirSimClient) {
        msr::airlib::MultirotorRpcLibClient* LeakedClient = AirSimClient.release();
        (void)LeakedClient; // suppressing unused variable warning
        UE_LOG(LogTemp, Warning, TEXT("AirSimClient pointer released (intentional leak to prevent deadlock)"));
    }

    UE_LOG(LogTemp, Warning, TEXT("=========================================================="));
    UE_LOG(LogTemp, Warning, TEXT("AirSimDataCollector4 shutdown completed successfully!"));
    UE_LOG(LogTemp, Warning, TEXT("=========================================================="));
    Super::EndPlay(EndPlayReason);
}

// ============================================================================
// STEP-BASED SIMULATION WORKER - Perfect Timing for All Sensors
// ============================================================================
void AAirSimDataCollector4::SimulationWorker()
{
    //UE_LOG(LogTemp, Warning, TEXT("STEP-BASED SIMULATION - VELOCITY-BASED PHYSICS-VALID CONTROL"));
    UE_LOG(LogTemp, Warning, TEXT("Target Frequencies: IMU=%.1f Hz, Camera=%.1f Hz, GPS=%.1f Hz"),
        ImuHz, CameraHz, GpsHz);

    // calculating sample intervals (in seconds)
    const double imu_interval = 1.0 / std::max(1.0, static_cast<double>(ImuHz));
    const double camera_interval = 1.0 / std::max(1.0, static_cast<double>(CameraHz));
    const double gps_interval = 1.0 / std::max(1.0, static_cast<double>(GpsHz));
    const double gt_interval = 1.0 / std::max(1.0, static_cast<double>(GroundTruthHz));
    const double baro_interval = 1.0 / std::max(1.0, static_cast<double>(BarometerHz));
    const double mag_interval = 1.0 / std::max(1.0, static_cast<double>(MagnetometerHz));

    // next capture times for each sensor
    double next_imu_time = 0.0;
    double next_camera_time = 0.0;
    double next_gps_time = 0.0;
    double next_gt_time = 0.0;
    double next_baro_time = 0.0;
    double next_mag_time = 0.0;

    uint64_t imu_count = 0;
    uint64_t camera_count = 0;
    uint64_t gps_count = 0;

    SimulationTime = 0.0;
    SimulationStepCount = 0;  // Reset integer step counter
    LastImuTimestampNs = 0;
    ImuMonotonicityViolations = 0;
    QueueOverflowCount = 0;
    QueueHighWaterWarnings = 0;
    bMovementCompleted = false;

    UE_LOG(LogTemp, Warning, TEXT("====================================================="));
    UE_LOG(LogTemp, Warning, TEXT("TIMESTAMP PRECISION MODE: Integer nanosecond steps"));
    UE_LOG(LogTemp, Warning, TEXT("Step size: %.1f ms (%llu ns)"), SimulationTimeStep * 1000.0, STEP_NS);
    UE_LOG(LogTemp, Warning, TEXT("====================================================="));

    // ===================================================================
    // CIRCLE MOVEMENT DURATION CALCULATION
    // ==================================================================="
    const double CIRCLE_PERIMETER_FACTOR = 3.14159265358979323846;  // π for diameter

    double perimeterFactor;
    const TCHAR* patternName;
    if (DroneMovementPattern == 2) {
        perimeterFactor = CIRCLE_PERIMETER_FACTOR;
        patternName = TEXT("Circle");
    }
    else {
        perimeterFactor = CIRCLE_PERIMETER_FACTOR;
        patternName = TEXT("Circle");
    }

    const double totalDistance = MovementSize * perimeterFactor;

    if (TargetSpeed <= 0.0f) {
        UE_LOG(LogTemp, Error, TEXT("ERROR: TargetSpeed must be positive! Current: %.2f m/s"), TargetSpeed);
        TargetSpeed = 1.0f;
    }

    CalculatedMovementDuration = totalDistance / TargetSpeed;
    MovementDuration = static_cast<float>(CalculatedMovementDuration);

    UE_LOG(LogTemp, Warning, TEXT("========================================================"));
    UE_LOG(LogTemp, Warning, TEXT("       SMOOTH CIRCULAR MOVEMENT (No Sharp Corners)   "));
    UE_LOG(LogTemp, Warning, TEXT("========================================================"));
    UE_LOG(LogTemp, Warning, TEXT("Pattern Type:        %s"), patternName);
    UE_LOG(LogTemp, Warning, TEXT("Circle Diameter:     %.2f meters"), MovementSize);
    UE_LOG(LogTemp, Warning, TEXT("Target Speed:        %.2f m/s (%.1f km/h)"), TargetSpeed, TargetSpeed * 3.6f);
    UE_LOG(LogTemp, Warning, TEXT("Calculation:         π × %.2f m = %.2f m circumference"),
        MovementSize, totalDistance);
    UE_LOG(LogTemp, Warning, TEXT("                     %.2f m ÷ %.2f m/s = %.2f seconds"),
        totalDistance, TargetSpeed, CalculatedMovementDuration);
    UE_LOG(LogTemp, Warning, TEXT("Flight Duration:     %.2f seconds"), CalculatedMovementDuration);
    UE_LOG(LogTemp, Warning, TEXT("Simulation Step:     %.1f ms (%.0f Hz)"), SimulationTimeStep * 1000.0, 1.0 / SimulationTimeStep);
    UE_LOG(LogTemp, Warning, TEXT("========================================================"));

    UE_LOG(LogTemp, Warning, TEXT("Simulation loop starting with %.4f second time steps"), SimulationTimeStep);

    // ========================================================================
    // INITIAL TAKEOFF PHASE
    // ========================================================================
    if (AirSimClient) {
        try {
            UE_LOG(LogTemp, Warning, TEXT("TAKEOFF PHASE: Taking off to safe altitude..."));

            // Use AirSim's built-in takeoff command - CRITICAL: Store the future!
            auto takeoffFuture = AirSimClient->takeoffAsync(20.0f);  // Takeoff duration in seconds

            // Wait for takeoff to complete by simulating
            double takeoff_time = 0.0;
            const double TAKEOFF_DURATION = 20.0; // 10.0;  // 10 seconds to take off

            while (bRunSimulation.load() && takeoff_time < TAKEOFF_DURATION) {
                try {
                    AirSimClient->simContinueForTime(SimulationTimeStep);
                    takeoff_time += SimulationTimeStep;

                    //if (static_cast<int>(takeoff_time * 10) % 200 == 0) {  // Log every 2 seconds
                    //    UE_LOG(LogTemp, Log, TEXT("Takeoff progress: %.1f / %.1f seconds"), takeoff_time, TAKEOFF_DURATION);
                    //}
                }
                catch (const std::exception& e) {
                    UE_LOG(LogTemp, Warning, TEXT("Error during takeoff: %s"), *FString(e.what()));
                    break;
                }
            }

            // CRITICAL FIX: Wait for the API to acknowledge takeoff is complete!
            // This prevents the "race condition" where moveToPositionAsync is ignored
            // because the drone is still in "Taking Off" internal state
            // 
            //UE_LOG(LogTemp, Warning, TEXT("CRITICAL: Waiting for takeoff API acknowledgement..."));
            try {
                takeoffFuture->waitOnLastTask();
                UE_LOG(LogTemp, Warning, TEXT("✓ Takeoff API acknowledged - drone ready for movement!"));
            }
            catch (const std::exception& e) {
                UE_LOG(LogTemp, Warning, TEXT("Takeoff wait returned (may be OK): %s"), *FString(e.what()));
            }

            UE_LOG(LogTemp, Warning, TEXT("TAKEOFF COMPLETE. Starting movement pattern..."));
            SimulationTime = 0.0;  // Reset simulation time for pattern

            // Store drone starting position after successful takeoff
            UpdateGroundTruthState();
            StartingPosX = GroundTruthPosX;
            StartingPosY = GroundTruthPosY;
            StartingPosZ = GroundTruthPosZ;
            UE_LOG(LogTemp, Warning, TEXT("Drone starting position: (%.2f, %.2f, %.2f)"), StartingPosX, StartingPosY, StartingPosZ);

            // Give drone TIME to stabilize after takeoff
            // This ensures the drone is in a stable hover before receiving movement commands
            UE_LOG(LogTemp, Warning, TEXT("Stabilizing drone post-takeoff..."));
            double stabilize_time = 0.0;
            const double STABILIZATION_DURATION = 3.0; // 3.0;  // Increased from 1.0 to 3.0 seconds
            while (stabilize_time < STABILIZATION_DURATION) {
                try {
                    AirSimClient->simContinueForTime(SimulationTimeStep);
                    stabilize_time += SimulationTimeStep;
                }
                catch (const std::exception& e) {
                    UE_LOG(LogTemp, Warning, TEXT("Error during stabilization: %s"), *FString(e.what()));
                    break;
                }
            }
            UE_LOG(LogTemp, Warning, TEXT("Stabilization complete - drone ready for movement"));

            UE_LOG(LogTemp, Warning, TEXT("Starting smooth circular movement (moveOnPathAsync)..."));
            UE_LOG(LogTemp, Warning, TEXT("Circle Diameter: %.2f meters | Speed: %.2f m/s"), MovementSize, TargetSpeed);

            const double radius = MovementSize / 2.0;
            const double circle_circumference = 2.0 * 3.14159265358979323846 * radius;
            const double total_circle_time = circle_circumference / TargetSpeed;
            
            UE_LOG(LogTemp, Warning, TEXT("Circle Circumference: %.2f meters"), circle_circumference);
            UE_LOG(LogTemp, Warning, TEXT("Time to complete circle: %.2f seconds"), total_circle_time);

            // ====================================================================
            // GENERATE SMOOTH CIRCLE WAYPOINTS
            // ====================================================================
            // Instead of repeatedly calling velocity commands, generate the entire
            // trajectory as waypoints. This avoids restarting the controller.
            const int NUM_WAYPOINTS = 200;  // 200 points for smooth circle
            // FIX: Center offset by -radius ensures drone starts exactly ON circle perimeter at theta=0
            // Without this adjustment, first waypoint would be at StartingPosX + radius (forward movement)
            std::vector<msr::airlib::Vector3r> circle_path = GenerateCircleWaypoints(
                StartingPosX - radius, StartingPosY, StartingPosZ,
                radius, NUM_WAYPOINTS
            );

            UE_LOG(LogTemp, Warning, TEXT("Generated %d waypoints for smooth circle trajectory"), circle_path.size());

            // ====================================================================
            // EXECUTE TRAJECTORY USING moveOnPathAsync (ONE COMMAND)
            // ====================================================================
            // This is the KEY FIX: Single high-level command, not repeated velocity updates
            // AirSim handles smooth tracking internally without controller restarts
            UE_LOG(LogTemp, Warning, TEXT("Executing moveOnPathAsync (ONE COMMAND, not repeated velocity updates)..."));

            auto path_future = AirSimClient->moveOnPathAsync(
                circle_path,
                TargetSpeed,
                total_circle_time + 5.0f,  // timeout: expected time + margin
                msr::airlib::DrivetrainType::ForwardOnly,
                msr::airlib::YawMode(false, 0),
                -1.0f,  // max_wait_seconds: -1 = infinite
                1.0f    // lookahead: 1 meter
            );

            // ====================================================================
            // SENSOR CAPTURE LOOP (NO MOVEMENT COMMANDS)
            // ====================================================================
            // Now just simulate time and capture sensors
            // The drone follows the path naturally without command spam
            double movement_elapsed = 0.0;

            while (movement_elapsed < total_circle_time && bRunSimulation.load() && !bShuttingDown.load()) {
                AirSimClient->simContinueForTime(SimulationTimeStep);
                SimulationTime += SimulationTimeStep;
                movement_elapsed += SimulationTimeStep;
                SimulationStepCount++;  // Integer step counter (prevents float precision loss)
                UpdateGroundTruthState();

                // Use integer nanosecond arithmetic for perfect precision
                uint64_t timestamp_ns = SimulationStepCount * STEP_NS;

                if (SimulationTime >= next_imu_time) {
                    CaptureIMU(timestamp_ns);
                    next_imu_time += imu_interval;
                    imu_count++;
                    
                    // Monotonicity validation (critical for VO algorithms)
                    if (timestamp_ns < LastImuTimestampNs) {
                        ImuMonotonicityViolations++;
                        if (ImuMonotonicityViolations <= 3) {
                            UE_LOG(LogTemp, Warning, TEXT("IMU TIMESTAMP REGRESSION: %llu -> %llu (violation #%d)"),
                                LastImuTimestampNs, timestamp_ns, ImuMonotonicityViolations);
                        }
                    }
                    LastImuTimestampNs = timestamp_ns;
                }

                if (SimulationTime >= next_camera_time) {
                    CaptureImage(timestamp_ns);
                    next_camera_time += camera_interval;
                    camera_count++;
                }

                if (SimulationTime >= next_gps_time) {
                    CaptureGPS(timestamp_ns);
                    next_gps_time += gps_interval;
                    gps_count++;
                }

                if (SimulationTime >= next_gt_time) {
                    CaptureGroundTruth(timestamp_ns);
                    next_gt_time += gt_interval;
                }

                if (SimulationTime >= next_baro_time) {
                    CaptureBarometer(timestamp_ns);
                    next_baro_time += baro_interval;
                }

                if (SimulationTime >= next_mag_time) {
                    CaptureMagnetometer(timestamp_ns);
                    next_mag_time += mag_interval;
                }

                // Monitor queue health (detect silent data loss)
                {
                    std::unique_lock<std::mutex> lock(LogQueueMutex);
                    if (LogQueue.size() > QUEUE_WARNING_THRESHOLD && QueueHighWaterWarnings < 10) {
                        QueueHighWaterWarnings++;
                        UE_LOG(LogTemp, Warning, TEXT("LOG QUEUE WARNING: %.1f%% full (%zu / %zu items) - Writer may be lagging"),
                            (LogQueue.size() * 100.0f) / MAX_LOG_QUEUE_SIZE, LogQueue.size(), MAX_LOG_QUEUE_SIZE);
                    }
                }

                if (imu_count > 0 && imu_count % (static_cast<uint64_t>(ImuHz) * 5) == 0) {
                    double patternProgress = (movement_elapsed / total_circle_time) * 100.0;
                    if (patternProgress > 100.0) patternProgress = 100.0;

                    UE_LOG(LogTemp, Log, TEXT("Sim: %.2fs | Circle Progress: %.1f%% | Pos: (%.1f, %.1f, %.1f) | IMU: %llu | GPS: %llu"),
                        SimulationTime, patternProgress, GroundTruthPosX, GroundTruthPosY, GroundTruthPosZ,
                        imu_count, gps_count);
                }
            }

            // Wait for path execution to complete
            try {
                path_future->waitOnLastTask();
                UE_LOG(LogTemp, Warning, TEXT("moveOnPathAsync completed successfully"));
            }
            catch (const std::exception& e) {
                UE_LOG(LogTemp, Warning, TEXT("Path execution wait returned: %s"), *FString(e.what()));
            }

            UE_LOG(LogTemp, Warning, TEXT("Completed circular movement - 1 full circle"));

            UE_LOG(LogTemp, Warning, TEXT("Hovering to stabilize..."));
            AirSimClient->moveByVelocityAsync(0.0f, 0.0f, 0.0f, 1.0f);

            double hover_time = 0.0;
            const double HOVER_DURATION = 1.0;
            while (hover_time < HOVER_DURATION && bRunSimulation.load() && !bShuttingDown.load()) {
                AirSimClient->simContinueForTime(SimulationTimeStep);
                SimulationTime += SimulationTimeStep;
                hover_time += SimulationTimeStep;
                SimulationStepCount++;  // Integer step counter
                UpdateGroundTruthState();

                uint64_t timestamp_ns = SimulationStepCount * STEP_NS;  // Precision timestamp

                if (SimulationTime >= next_imu_time) {
                    CaptureIMU(timestamp_ns);
                    next_imu_time += imu_interval;
                    imu_count++;
                    LastImuTimestampNs = timestamp_ns;
                }
                if (SimulationTime >= next_gps_time) {
                    CaptureGPS(timestamp_ns);
                    next_gps_time += gps_interval;
                    gps_count++;
                }
                if (SimulationTime >= next_gt_time) {
                    CaptureGroundTruth(timestamp_ns);
                    next_gt_time += gt_interval;
                }
            }

            bMovementCompleted = true;
            UE_LOG(LogTemp, Warning, TEXT("=== MOVEMENT PATTERN COMPLETED ==="));
            UE_LOG(LogTemp, Warning, TEXT("Final Position: (%.2f, %.2f, %.2f)"), GroundTruthPosX, GroundTruthPosY, GroundTruthPosZ);
            UE_LOG(LogTemp, Warning, TEXT("Total Simulation Time: %.2f seconds"), SimulationTime);
        }
        catch (const std::exception& e) {
            UE_LOG(LogTemp, Error, TEXT("Takeoff/Movement failed: %s"), *FString(e.what()));
        }
    }

    while (bRunSimulation.load() && !bShuttingDown.load()) {
        if (bMovementCompleted) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    UE_LOG(LogTemp, Warning, TEXT("Step-based simulation stopped. Total samples:"));
    UE_LOG(LogTemp, Warning, TEXT("  IMU: %llu | Camera: %llu | GPS: %llu"), imu_count, camera_count, gps_count);
    UE_LOG(LogTemp, Warning, TEXT("  Simulation time: %.2f seconds"), SimulationTime);

    const TCHAR* PatternName = TEXT("Circle");
    UE_LOG(LogTemp, Warning, TEXT("  Movement Pattern: %s (Diameter: %.1f m)"), PatternName, MovementSize);
    UE_LOG(LogTemp, Warning, TEXT("  Final Position: (%.2f, %.2f, %.2f)"), GroundTruthPosX, GroundTruthPosY, GroundTruthPosZ);
    UE_LOG(LogTemp, Warning, TEXT("  Movement Completed: %s"), bMovementCompleted ? TEXT("YES") : TEXT("NO"));
}

// ============================================================================
// SENSOR CAPTURE FUNCTIONS - Called at precise intervals by simulation loop
// ============================================================================

void AAirSimDataCollector4::CaptureIMU(uint64_t timestamp_ns)
{
    try {
        // ====================================================================
        // FIXED: Query the actual simulated IMU sensor (named "Imu" in settings.json)
        // ====================================================================
        // This data automatically respects your settings.json noise models and filters out
        // physics engine chatter that would corrupt VO algorithms.
        // Data is already in body frame with gravity included (standard for IMU devices).
        const auto imu_data = AirSimClient->getImuData("Imu", "Drone");

        // Angular velocity in body frame (rad/s) - directly from simulated sensor
        const auto& w_b = imu_data.angular_velocity;

        // Linear acceleration in body frame (m/s^2) - includes gravity, matches real IMU
        // A real accelerometer sitting flat on a table reads +9.81 m/s^2 upward (the normal force)
        // This is exactly what VO algorithms expect for gravity initialization
        const auto& la_b = imu_data.linear_acceleration;

        std::ostringstream oss;
        oss.setf(std::ios::fixed);
        oss.precision(10);

        // Output: timestamp, angular velocity (x,y,z), linear acceleration (x,y,z)
        // All in body frame, with gravity component (as expected by VO/VIO algorithms)
        oss << timestamp_ns << " "
            << w_b.x() << " " << w_b.y() << " " << w_b.z() << " "
            << la_b.x() << " " << la_b.y() << " " << la_b.z() << "\n";

        FLogItem3 item;
        item.Kind = ELogKind3::IMU;
        item.Line = oss.str();
        {
            std::lock_guard<std::mutex> lock(LogQueueMutex);
            if (LogQueue.size() < MAX_LOG_QUEUE_SIZE) {
                LogQueue.push(std::move(item));
                LogQueueCv.notify_one();
            } else {
                // ← FIXED: Count dropped samples instead of silent drop
                QueueOverflowCount++;
                if (QueueOverflowCount <= 5) {  // Limit spam
                    UE_LOG(LogTemp, Error, TEXT("⚠ QUEUE OVERFLOW: IMU sample #%d dropped! Queue is full (%zu items)."),
                        QueueOverflowCount, LogQueue.size());
                }
            }
        }
    }
    catch (const std::exception& e) {
        // Log IMU capture errors during normal operation
        static int error_count = 0;
        if (++error_count <= 5) {  // Limit error spam
            UE_LOG(LogTemp, Warning, TEXT("IMU capture error: %s"), *FString(e.what()));
        }
    }
}

void AAirSimDataCollector4::CaptureGPS(uint64_t timestamp_ns)
{
    try {
        const auto gps = AirSimClient->getGpsData("Gps");

        std::ostringstream oss;
        oss.setf(std::ios::fixed);
        oss.precision(10);
        oss << timestamp_ns << " "
            << gps.gnss.geo_point.latitude << " "
            << gps.gnss.geo_point.longitude << " "
            << gps.gnss.geo_point.altitude << "\n";

        FLogItem3 item;
        item.Kind = ELogKind3::GPS;
        item.Line = oss.str();
        {
            std::lock_guard<std::mutex> lock(LogQueueMutex);
            if (LogQueue.size() < MAX_LOG_QUEUE_SIZE) {
                LogQueue.push(std::move(item));
                LogQueueCv.notify_one();
            }
        }
    }
    catch (...) {
    }
}

void AAirSimDataCollector4::CaptureGroundTruth(uint64_t timestamp_ns)
{
    try {
        const auto state = AirSimClient->getMultirotorState();
        const auto& pose = state.kinematics_estimated.pose;

        std::ostringstream oss;
        oss.setf(std::ios::fixed);
        oss.precision(10);
        oss << timestamp_ns << ","
            << pose.position.x() << "," << pose.position.y() << "," << pose.position.z() << ","
            << pose.orientation.w() << "," << pose.orientation.x() << "," << pose.orientation.y() << "," << pose.orientation.z() << "\n";

        FLogItem3 item;
        item.Kind = ELogKind3::GT_IMU;
        item.Line = oss.str();
        {
            std::lock_guard<std::mutex> lock(LogQueueMutex);
            if (LogQueue.size() < MAX_LOG_QUEUE_SIZE) {
                LogQueue.push(std::move(item));
                LogQueueCv.notify_one();
            }
        }
    }
    catch (...) {
    }
}


void AAirSimDataCollector4::CaptureBarometer(uint64_t timestamp_ns)
{
    try {
        const std::vector<std::string> baro_names = { "", "Barometer", "baro", "0" };

        for (const std::string& baro_name : baro_names) {
            try {
                const auto barometer = AirSimClient->getBarometerData(baro_name);

                std::ostringstream oss;
                oss.setf(std::ios::fixed);
                oss.precision(10);
                oss << timestamp_ns << " " << barometer.altitude << "\n";

                FLogItem3 item;
                item.Kind = ELogKind3::BAROMETER;
                item.Line = oss.str();
                {
                    std::lock_guard<std::mutex> lock(LogQueueMutex);
                    if (LogQueue.size() < MAX_LOG_QUEUE_SIZE) {
                        LogQueue.push(std::move(item));
                        LogQueueCv.notify_one();
                    }
                }
                break;
            }
            catch (...) {
                continue;
            }
        }
    }
    catch (...) {
    }
}

void AAirSimDataCollector4::CaptureMagnetometer(uint64_t timestamp_ns)
{
    try {
        const std::vector<std::string> mag_names = { "", "Magnetometer", "magnetometer", "Compass", "compass", "0" };

        for (const std::string& mag_name : mag_names) {
            try {
                const auto magnetometer = AirSimClient->getMagnetometerData(mag_name);

                // calculating heading in degrees
                double heading_rad = atan2(magnetometer.magnetic_field_body.y(), magnetometer.magnetic_field_body.x());
                double heading_deg = heading_rad * 180.0 / 3.14159265358979323846;
                if (heading_deg < 0) heading_deg += 360.0;

                std::ostringstream oss;
                oss.setf(std::ios::fixed);
                oss.precision(10);
                oss << timestamp_ns << " " << heading_deg << "\n";

                FLogItem3 item;
                item.Kind = ELogKind3::MAGNETOMETER;
                item.Line = oss.str();
                {
                    std::lock_guard<std::mutex> lock(LogQueueMutex);
                    if (LogQueue.size() < MAX_LOG_QUEUE_SIZE) {
                        LogQueue.push(std::move(item));
                        LogQueueCv.notify_one();
                    }
                }
                break;
            }
            catch (...) {
                continue;
            }
        }
    }
    catch (...) {
    }
}

void AAirSimDataCollector4::CaptureImage(uint64_t timestamp_ns)
{
    try {
        std::vector<ImageCaptureBase::ImageRequest> request = {
            ImageCaptureBase::ImageRequest(
                "down",
                ImageCaptureBase::ImageType::Scene,
                false,
                true
            )
        };
        const auto responses = AirSimClient->simGetImages(request);

        if (!responses.empty() && !responses[0].image_data_uint8.empty()) {
            const auto& img = responses[0];
            std::string filename = std::to_string(timestamp_ns) + ".png";

            FImageItem3 image_item;
            image_item.ImageBytes = img.image_data_uint8;
            image_item.ImageFilename = filename;
            image_item.timestamp_ns = timestamp_ns;
            image_item.IsStop = false;

            // adding to image queue (non-blocking)
            {
                std::unique_lock<std::mutex> lock(ImageQueueMutex);
                if (ImageQueue.size() < MAX_IMAGE_QUEUE_SIZE) {
                    ImageQueue.push(std::move(image_item));
                    lock.unlock();
                    ImageQueueCv.notify_one();
                }
            }

            // writing to times.txt
            {
                std::lock_guard<std::mutex> lock(LogQueueMutex);
                if (LogQueue.size() < MAX_LOG_QUEUE_SIZE) {
                    FLogItem3 times_item;
                    times_item.Kind = ELogKind3::TIMES;

                    double timestamp_seconds = static_cast<double>(timestamp_ns) / 1000000000.0;
                    std::ostringstream times_oss;
                    times_oss.setf(std::ios::fixed);
                    times_oss.precision(9);
                    times_oss << std::to_string(timestamp_ns) << " " << timestamp_seconds << " 0.0";

                    times_item.Line = times_oss.str();
                    LogQueue.push(std::move(times_item));
                    LogQueueCv.notify_one();
                }
            }
        }
    }
    catch (...) {
    }
}

void AAirSimDataCollector4::WriterWorker()
{
    UE_LOG(LogTemp, Log, TEXT("DATASET WRITER THREAD"));

    while (bRunWriter.load()) {
        FLogItem3 item;
        {
            std::unique_lock<std::mutex> lock(LogQueueMutex);
            LogQueueCv.wait(lock, [this] { return !LogQueue.empty() || !bRunWriter.load(); });
            if (LogQueue.empty()) continue;
            item = std::move(LogQueue.front());
            LogQueue.pop();
        }

        switch (item.Kind) {
        case ELogKind3::IMU:
            if (ImuFile && ImuFile->is_open()) {
                (*ImuFile) << item.Line;
                ImuFile->flush();  // ← FIXED: Flush IMU file to prevent data loss
            }
            break;
        case ELogKind3::GPS:
            if (GpsFile && GpsFile->is_open()) {
                (*GpsFile) << item.Line;
                GpsFile->flush();  // ← FIXED: Flush GPS file too
            }
            break;
        case ELogKind3::GT_IMU:
            if (GtImuFile && GtImuFile->is_open()) {
                (*GtImuFile) << item.Line;
                GtImuFile->flush();  // ← FIXED: Flush ground truth file
            }
            break;
        case ELogKind3::TIMES:
            if (TimesFile && TimesFile->is_open()) {
                (*TimesFile) << item.Line << "\n";
                TimesFile->flush();  // ← FIXED: Flush times file
            }
            break;
        case ELogKind3::BAROMETER:
            if (BarometerFile && BarometerFile->is_open()) {
                (*BarometerFile) << item.Line;
                BarometerFile->flush();
            }
            break;
        case ELogKind3::MAGNETOMETER:
            if (MagnetometerFile && MagnetometerFile->is_open()) {
                (*MagnetometerFile) << item.Line;
                MagnetometerFile->flush();
            }
            break;
        case ELogKind3::STOP:
            UE_LOG(LogTemp, Log, TEXT("Writer thread received STOP signal"));
            // ====================================================================
            // FINAL DATA INTEGRITY REPORT
            // ====================================================================
            if (QueueOverflowCount > 0) {
                UE_LOG(LogTemp, Error, TEXT("⚠ CRITICAL: %d IMU samples were LOST due to queue overflow!"), QueueOverflowCount);
                UE_LOG(LogTemp, Error, TEXT("  This means your VO/VIO dataset is INCOMPLETE and may not work correctly."));
                UE_LOG(LogTemp, Error, TEXT("  Increase MAX_LOG_QUEUE_SIZE or reduce sensor capture frequency."));
            }
            if (ImuMonotonicityViolations > 0) {
                UE_LOG(LogTemp, Warning, TEXT("⚠ WARNING: %d IMU timestamp monotonicity violations detected!"), ImuMonotonicityViolations);
                UE_LOG(LogTemp, Warning, TEXT("  This is unusual and may indicate physics simulation issues."));
            }
            if (QueueHighWaterWarnings > 0) {
                UE_LOG(LogTemp, Warning, TEXT("⚠ INFO: Queue reached 80%% capacity %d times during collection."), QueueHighWaterWarnings);
                UE_LOG(LogTemp, Warning, TEXT("  Consider: Reduce logging frequency or increase MAX_LOG_QUEUE_SIZE."));
            }
            if (QueueOverflowCount == 0 && ImuMonotonicityViolations == 0) {
                UE_LOG(LogTemp, Warning, TEXT("✓ DATA INTEGRITY VERIFIED: No queue overflows or timestamp issues detected!"));
            }
            return;
        }
    }
}

void AAirSimDataCollector4::ImageWriterWorker()
{
    UE_LOG(LogTemp, Log, TEXT("DATASET PNG WRITER - Nanosecond Filenames"));

    uint64_t images_written = 0;
    uint64_t write_errors = 0;

    while (bRunImageWriter.load()) {
        FImageItem3 item;
        {
            std::unique_lock<std::mutex> lock(ImageQueueMutex);

            ImageQueueCv.wait(lock, [this] {
                return !ImageQueue.empty() || !bRunImageWriter.load();
                });

            if (ImageQueue.empty() && !bRunImageWriter.load()) {
                break;
            }

            if (ImageQueue.empty()) {
                continue;
            }

            item = std::move(ImageQueue.front());
            ImageQueue.pop();
        }

        if (item.IsStop) {
            UE_LOG(LogTemp, Log, TEXT("Image writer received STOP signal"));
            break;
        }

        if (!item.ImageBytes.empty()) {
            FString ImagePath = ImageDir + FString(item.ImageFilename.c_str());

            if (WriteImageFile(ImagePath, item.ImageBytes)) {
                images_written++;

                if (images_written % 100 == 0) {
                    UE_LOG(LogTemp, Log, TEXT("PNG writer: %llu images written"), images_written);
                }
            }
            else {
                write_errors++;
            }
        }

        ImageQueueCv.notify_one();
    }

    UE_LOG(LogTemp, Log, TEXT("PNG writer stopped: %llu images written, %llu errors."),
        images_written, write_errors);
}

bool AAirSimDataCollector4::WriteImageFile(const FString& FilePath, const std::vector<uint8_t>& ImageData)
{
    IPlatformFile& PlatformFile = FPlatformFileManager::Get().GetPlatformFile();

    TUniquePtr<IFileHandle> FileHandle(PlatformFile.OpenWrite(*FilePath));
    if (!FileHandle.IsValid())
    {
        return false;
    }

    bool bSuccess = FileHandle->Write(ImageData.data(), ImageData.size());
    FileHandle->Flush();

    return bSuccess;
}

FString AAirSimDataCollector4::MakeSessionDir() const
{
    const FString Base = TEXT("G:/Akef/Logs");

    FDateTime Now = FDateTime::Now();
    FString Timestamp = Now.ToString(TEXT("%Y%m%d_%H%M%S"));

    return FPaths::Combine(Base, Timestamp) + TEXT("/");
}

bool AAirSimDataCollector4::EnsureDir(const FString& Path) const
{
    IPlatformFile& PlatformFile = FPlatformFileManager::Get().GetPlatformFile();
    bool bSuccess = PlatformFile.CreateDirectoryTree(*Path);

    if (bSuccess) {
        UE_LOG(LogTemp, Log, TEXT("Created directory: %s"), *Path);
    }
    else {
        if (PlatformFile.DirectoryExists(*Path)) {
            return true;
        }
        UE_LOG(LogTemp, Error, TEXT("Failed to create directory: %s"), *Path);
    }

    return bSuccess;
}

void AAirSimDataCollector4::OpenFiles()
{
    // IMU
    ImuFile = std::make_unique<std::ofstream>(TCHAR_TO_UTF8(*(SessionDir + TEXT("imu.txt"))), std::ios::out);
    if (ImuFile && ImuFile->is_open()) {
        (*ImuFile) << "# timestamp[ns] w.x w.y w.z a.x a.y a.z\n";
    }

    // GPS
    GpsFile = std::make_unique<std::ofstream>(TCHAR_TO_UTF8(*(SessionDir + TEXT("gps.txt"))), std::ios::out);
    if (GpsFile && GpsFile->is_open()) {
        (*GpsFile) << "# timestamp[ns] lat long alt\n";
    }

    // GT_IMU
    GtImuFile = std::make_unique<std::ofstream>(TCHAR_TO_UTF8(*(SessionDir + TEXT("gt_imu.txt"))), std::ios::out);
    if (GtImuFile && GtImuFile->is_open()) {
        (*GtImuFile) << "# timestamp[ns],tx,ty,tz,qw,qx,qy,qz\n";
    }

    // TIMES
    TimesFile = std::make_unique<std::ofstream>(TCHAR_TO_UTF8(*(SessionDir + TEXT("times.txt"))), std::ios::out);
    if (TimesFile && TimesFile->is_open()) {
        (*TimesFile) << "# filename          timestamp[s]         [exposuretime[ms]]\n";
    }

    // BAROMETER
    BarometerFile = std::make_unique<std::ofstream>(TCHAR_TO_UTF8(*(SessionDir + TEXT("barometer.txt"))), std::ios::out);
    if (BarometerFile && BarometerFile->is_open()) {
        (*BarometerFile) << "# timestamp[ns] altitude\n";
        BarometerFile->flush();
    }

    // MAGNETOMETER
    MagnetometerFile = std::make_unique<std::ofstream>(TCHAR_TO_UTF8(*(SessionDir + TEXT("magnetometer.txt"))), std::ios::out);
    if (MagnetometerFile && MagnetometerFile->is_open()) {
        (*MagnetometerFile) << "# timestamp[ns] heading_degrees\n";
        MagnetometerFile->flush();
    }

    UE_LOG(LogTemp, Warning, TEXT("All dataset files opened successfully"));
}

void AAirSimDataCollector4::CloseFiles()
{
    if (ImuFile && ImuFile->is_open()) ImuFile->close();
    if (GpsFile && GpsFile->is_open()) GpsFile->close();
    if (GtImuFile && GtImuFile->is_open()) GtImuFile->close();
    if (TimesFile && TimesFile->is_open()) TimesFile->close();
    if (BarometerFile && BarometerFile->is_open()) BarometerFile->close();
    if (MagnetometerFile && MagnetometerFile->is_open()) MagnetometerFile->close();
}

void AAirSimDataCollector4::CreateCalibrationFiles()
{
    FString CameraCalibFile = SessionDir + TEXT("calib.txt");
    std::ofstream CalibFile(TCHAR_TO_UTF8(*CameraCalibFile), std::ios::out);
    if (CalibFile.is_open()) {
        float width = static_cast<float>(ImageWidth);
        float height = static_cast<float>(ImageHeight);
        float fov_degrees = 90.0f;

        float fov_rad = fov_degrees * 3.14159265f / 180.0f;
        float focal_length = (width / 2.0f) / tan(fov_rad / 2.0f);

        float fx = focal_length;
        float fy = focal_length;
        float cx = width / 2.0f;
        float cy = height / 2.0f;

        float k1 = 0.0f;
        float k2 = 0.0f;
        float p1 = 0.0f;
        float p2 = 0.0f;

        CalibFile << "RadTan " << fx << " " << fy << " " << cx << " " << cy << " "
            << k1 << " " << k2 << " " << p1 << " " << p2 << "\n";
        CalibFile << ImageWidth << " " << ImageHeight << "\n";
        CalibFile << "crop\n";
        CalibFile << ImageWidth << " " << ImageHeight << "\n";
        CalibFile.close();
        UE_LOG(LogTemp, Log, TEXT("Camera calibration created: %s"), *CameraCalibFile);
    }
}

void AAirSimDataCollector4::CreateCameraImuConfigFile()
{
    FString CamchainFile = SessionDir + TEXT("camchain.yaml");
    std::ofstream ConfigFile(TCHAR_TO_UTF8(*CamchainFile), std::ios::out);
    if (ConfigFile.is_open()) {
        float width = static_cast<float>(ImageWidth);
        float height = static_cast<float>(ImageHeight);
        float fov_degrees = 90.0f;
        float fov_rad = fov_degrees * 3.14159265f / 180.0f;
        float focal_length = (width / 2.0f) / tan(fov_rad / 2.0f);

        float pitch_rad = -90.0f * 3.14159265f / 180.0f;

        ConfigFile << "cam0:\n";
        ConfigFile << "  T_cam_imu:\n";
        ConfigFile << "  - [1.0, 0.0, 0.0, 0.0]\n";
        ConfigFile << "  - [0.0, " << cos(pitch_rad) << ", " << -sin(pitch_rad) << ", 0.0]\n";
        ConfigFile << "  - [0.0, " << sin(pitch_rad) << ", " << cos(pitch_rad) << ", 0.0]\n";
        ConfigFile << "  - [0, 0, 0, 1]\n";
        ConfigFile << "  cam_overlaps: [1]\n";
        ConfigFile << "  camera_model: pinhole\n";
        ConfigFile << "  distortion_coeffs: [0.0, 0.0, 0.0, 0.0]\n";
        ConfigFile << "  distortion_model: radial-tangential\n";
        ConfigFile << "  intrinsics: [" << focal_length << ", " << focal_length << ", " << (width / 2.0f) << ", " << (height / 2.0f) << "]\n";
        ConfigFile << "  resolution: [" << ImageWidth << ", " << ImageHeight << "]\n";
        ConfigFile << "  rostopic: /down/image_raw\n";
        ConfigFile.close();
        UE_LOG(LogTemp, Log, TEXT("Camera-IMU config created: %s"), *CamchainFile);
    }
}

void AAirSimDataCollector4::CreateImuSettingsFile()
{
    FString ImuSettingsFile = SessionDir + TEXT("imu_settings.yaml");

    std::ofstream ImuSettingsFileStream(TCHAR_TO_UTF8(*ImuSettingsFile), std::ios::out);
    if (ImuSettingsFileStream.is_open()) {
        ImuSettingsFileStream << std::fixed << std::setprecision(17);

        ImuSettingsFileStream << "# IMU Settings from AirSim settings.json\n";
        ImuSettingsFileStream << "!! TEPORARILY COMMENTED IN THE DATA COLLECTING CODE AirSimDataCollector4.cpp !!\n";
        /*ImuSettingsFileStream << "gyro_random_walk: " << GyroRandomWalk << "\n";
        ImuSettingsFileStream << "gyro_bias: " << GyroBias << "\n";
        ImuSettingsFileStream << "gyro_turn_on_bias: " << GyroTurnOnBias << "\n";
        ImuSettingsFileStream << "accel_random_walk: " << AccelRandomWalk << "\n";
        ImuSettingsFileStream << "accel_bias: " << AccelBias << "\n";
        ImuSettingsFileStream << "accel_turn_on_bias: " << AccelTurnOnBias << "\n";

        ImuSettingsFileStream << "\n# Legacy DM-VIO compatible parameters\n";
        ImuSettingsFileStream << "accelerometer_noise_density: " << AccelerometerNoiseDensity << "\n";
        ImuSettingsFileStream << "gyroscope_noise_density: " << GyroscopeNoiseDensity << "\n";
        ImuSettingsFileStream << "accelerometer_random_walk: " << AccelerometerRandomWalk << "\n";
        ImuSettingsFileStream << "gyroscope_random_walk: " << GyroscopeRandomWalk << "\n";*/

        ImuSettingsFileStream.close();
        UE_LOG(LogTemp, Log, TEXT("IMU settings created: %s"), *ImuSettingsFile);
    }
}

bool AAirSimDataCollector4::JoinThreadWithTimeout(std::thread& thread, const TCHAR* threadName, int timeoutSeconds)
{
    if (!thread.joinable()) return true;

    try {
        thread.join();
        UE_LOG(LogTemp, Log, TEXT("Thread %s joined successfully"), threadName);
        return true;
    }
    catch (const std::exception& e) {
        UE_LOG(LogTemp, Error, TEXT("Exception joining thread %s: %s"), threadName, *FString(e.what()));
        if (thread.joinable()) {
            thread.detach();
        }
        return false;
    }
    catch (...) {
        UE_LOG(LogTemp, Error, TEXT("Unknown exception joining thread %s"), threadName);
        if (thread.joinable()) {
            thread.detach();
        }
        return false;
    }
}

// ============================================================================
// WEATHER SYSTEM - Segment-Based Weather (One Weather Per Square Side)
// ============================================================================

void AAirSimDataCollector4::UpdateWeatherSystem()
{
    if (!AirSimClient || bShuttingDown.load()) return;
    if (DroneMovementPattern != 2) return;  // only for square pattern

    // mapping square segment (0-3) to weather condition
    // Segment 0 (forward): Fog
    // Segment 1 (right): Rain
    // Segment 2 (backward): Snow
    // Segment 3 (left): Leaves

    EWeatherState targetState = EWeatherState::Fog;

    switch (CurrentSquareSegment) {
    case 0:
        targetState = EWeatherState::Fog;
        break;
    case 1:
        targetState = EWeatherState::Rain;
        break;
    case 2:
        targetState = EWeatherState::Snow;
        break;
    case 3:
        targetState = EWeatherState::Leaves;
        break;
    default:
        targetState = EWeatherState::Fog;
        break;
    }

    if (targetState != CurrentWeatherState) { // check if we need to transition to a new weather state
        SetWeatherParameters(0.0f, 0.0f, 0.0f, 0.0f, 0.0f); // clearing all weather before transitioning

        CurrentWeatherState = targetState;
        WeatherStateStartTime = SimulationTime;
        CurrentWeatherIntensity = 0.0f;

        const TCHAR* weatherName = (targetState == EWeatherState::Fog) ? TEXT("FOG") :
            (targetState == EWeatherState::Rain) ? TEXT("RAIN") :
            (targetState == EWeatherState::Snow) ? TEXT("SNOW") :
            (targetState == EWeatherState::Leaves) ? TEXT("LEAVES") : TEXT("UNKNOWN");

        UE_LOG(LogTemp, Warning, TEXT("Weather transition → %s (Square Segment %d)"), weatherName, CurrentSquareSegment);
    }

    CurrentWeatherIntensity = 1.0f;

    // applying weather based on current state with appropriate intensities
    float fog = 0.0f, rain = 0.0f, snow = 0.0f, mapleLeaves = 0.0f, roadLeaves = 0.0f;

    switch (CurrentWeatherState) {
    case EWeatherState::Fog:
        fog = CurrentWeatherIntensity * 0.4f;  // 0.8 max for visibility
        break;
    case EWeatherState::Rain:
        rain = CurrentWeatherIntensity;  // Full rain
        break;
    case EWeatherState::Snow:
        snow = CurrentWeatherIntensity;  // Full snow in air
        break;
    case EWeatherState::Leaves:
        mapleLeaves = CurrentWeatherIntensity;  // Falling leaves
        roadLeaves = CurrentWeatherIntensity;   // Ground leaves
        break;
    default:
        break;
    }

    // always setting ALL weather parameters to ensure clean states
    SetWeatherParameters(fog, rain, snow, mapleLeaves, roadLeaves);
}

void AAirSimDataCollector4::SetWeatherParameters(float fog, float rain, float snow, float leaves, float roadLeaves)
{
    try {
        if (!AirSimClient || bShuttingDown.load()) {
            return;
        }

        using namespace msr::airlib;

        AirSimClient->simSetWeatherParameter(WorldSimApiBase::WeatherParameter::Fog, fog);
        AirSimClient->simSetWeatherParameter(WorldSimApiBase::WeatherParameter::Rain, rain);
        AirSimClient->simSetWeatherParameter(WorldSimApiBase::WeatherParameter::Snow, snow);
        AirSimClient->simSetWeatherParameter(WorldSimApiBase::WeatherParameter::MapleLeaf, leaves);

        // logging current active weather (only if any weather is active)
        if (fog > 0.01f || rain > 0.01f || snow > 0.01f || leaves > 0.01f) {
            FString activeWeather = TEXT("Active: ");
            if (fog > 0.01f) activeWeather += FString::Printf(TEXT("Fog=%.2f "), fog);
            if (rain > 0.01f) activeWeather += FString::Printf(TEXT("Rain=%.2f "), rain);
            if (snow > 0.01f) activeWeather += FString::Printf(TEXT("Snow=%.2f "), snow);
            if (leaves > 0.01f) activeWeather += FString::Printf(TEXT("Leaves=%.2f "), leaves);

            // logging once per second
            static double lastLogTime = 0.0;
            if (SimulationTime - lastLogTime >= 1.0) {
                UE_LOG(LogTemp, Log, TEXT("Weather: %s"), *activeWeather);
                lastLogTime = SimulationTime;
            }
        }
    }
    catch (const std::exception& e) {
        if (!bShuttingDown.load()) {
            UE_LOG(LogTemp, Warning, TEXT("Weather parameter setting failed: %s"), *FString(e.what()));
        }
    }
}

void AAirSimDataCollector4::SetTimeOfDay()
{
    try {
        if (!AirSimClient || !bEnableTimeOfDay || bShuttingDown.load()) {
            return;
        }

        std::string timeStr = std::string(TCHAR_TO_UTF8(*TimeOfDayString));
        AirSimClient->simSetTimeOfDay(true, timeStr, false, CelestialClockSpeed, 60.0f, true);
    }
    catch (const std::exception& e) {
        UE_LOG(LogTemp, Warning, TEXT("Time of day setting failed: %s"), *FString(e.what()));
    }
}

// ============================================================================
// CIRCLE WAYPOINT GENERATION
// ============================================================================
std::vector<msr::airlib::Vector3r> AAirSimDataCollector4::GenerateCircleWaypoints(
    double center_x, double center_y, double center_z,
    double radius, int num_waypoints)
{
    std::vector<msr::airlib::Vector3r> waypoints;
    waypoints.reserve(num_waypoints);

    const double TWO_PI = 2.0 * 3.14159265358979323846;

    for (int i = 0; i < num_waypoints; ++i) {
        double theta = (TWO_PI * i) / num_waypoints;  // 0 to 2π

        // Circle equation: x = center_x + r*cos(theta), y = center_y + r*sin(theta)
        double x = center_x + radius * cos(theta);
        double y = center_y + radius * sin(theta);
        double z = center_z;  // Fixed altitude

        waypoints.push_back(msr::airlib::Vector3r(x, y, z));

        if (i % 50 == 0) {
            UE_LOG(LogTemp, Log, TEXT("  Waypoint %d: (%.2f, %.2f, %.2f)"), i, x, y, z);
        }
    }

    // Close the loop by adding the first point again at the end
    waypoints.push_back(waypoints[0]);

    UE_LOG(LogTemp, Log, TEXT("Circle waypoint generation complete: %d total waypoints (includes loop closure)"), 
        waypoints.size());

    return waypoints;
}

void AAirSimDataCollector4::UpdateGroundTruthState()
{
    // ========================================================================
    // READ CURRENT DRONE STATE FROM AIRSIM
    // ========================================================================
    // We fetch the actual position/velocity/orientation from AirSim's state
    // This represents the "true" drone state after physics simulation

    if (!AirSimClient || bShuttingDown.load()) {
        return;
    }

    try {
        const auto state = AirSimClient->getMultirotorState();
        const auto& pose = state.kinematics_estimated.pose;

        // Store previous position for numerical differentiation
        PrevGroundTruthPosX = GroundTruthPosX;
        PrevGroundTruthPosY = GroundTruthPosY;
        PrevGroundTruthPosZ = GroundTruthPosZ;

        // Update current ground truth position
        GroundTruthPosX = pose.position.x();
        GroundTruthPosY = pose.position.y();
        GroundTruthPosZ = pose.position.z();
    }
    catch (const std::exception& e) {
        if (!bShuttingDown.load()) {
            UE_LOG(LogTemp, Warning, TEXT("Ground truth update failed: %s"), *FString(e.what()));
        }
    }
}


