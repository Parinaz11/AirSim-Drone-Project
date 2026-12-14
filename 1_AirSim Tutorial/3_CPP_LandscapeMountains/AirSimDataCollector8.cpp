// AirSimDataCollector8.cpp
// See header for an overview. All text in this file is plain ASCII on purpose.

#include "AirSimDataCollector8.h"
#include "Async/Async.h"
#include "HAL/PlatformFilemanager.h"
#include "HAL/PlatformProcess.h"
#include "HAL/FileManager.h"
#include "Misc/Paths.h"
#include "Misc/DateTime.h"
#include <cstdio>
#include <cmath>
#include <chrono>
#include <algorithm>
#include <sstream>
#include <iomanip>
#include "AirLib/include/vehicles/multirotor/api/MultirotorRpcLibClient.hpp"
#include "AirLib/include/common/ImageCaptureBase.hpp"
#include "AirLib/include/sensors/imu/ImuBase.hpp"
#include "AirLib/include/sensors/gps/GpsBase.hpp"
#include "AirLib/include/sensors/barometer/BarometerBase.hpp"
#include "AirLib/include/sensors/magnetometer/MagnetometerBase.hpp"

using namespace msr::airlib;

namespace
{
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kG = 9.80665;

    inline double WrapPi(double a)
    {
        while (a > kPi) a -= 2.0 * kPi;
        while (a < -kPi) a += 2.0 * kPi;
        return a;
    }

    inline double ClampD(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

    inline double SmoothStep01(double x)
    {
        if (x <= 0.0) return 0.0;
        if (x >= 1.0) return 1.0;
        return x * x * (3.0 - 2.0 * x);
    }

    template <typename Q>
    inline double YawFromQuat(const Q& q)
    {
        const double w = q.w(), x = q.x(), y = q.y(), z = q.z();
        return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    }

    inline std::string ToStd(const FString& S) { return std::string(TCHAR_TO_UTF8(*S)); }

    // integer nanoseconds -> "seconds.nnnnnnnnn" without any floating point rounding
    inline std::string NsToSecString(uint64_t ns)
    {
        char b[48];
        std::snprintf(b, sizeof(b), "%llu.%09llu",
            static_cast<unsigned long long>(ns / 1000000000ULL),
            static_cast<unsigned long long>(ns % 1000000000ULL));
        return std::string(b);
    }

    struct FDoneGuard
    {
        std::atomic<bool>& Flag;
        explicit FDoneGuard(std::atomic<bool>& F) : Flag(F) {}
        ~FDoneGuard() { Flag.store(true); }
    };
}

// ============================================================================
// Lifecycle
// ============================================================================
AAirSimDataCollector8::AAirSimDataCollector8()
{
    PrimaryActorTick.bCanEverTick = false;
}

void AAirSimDataCollector8::BeginPlay()
{
    Super::BeginPlay();

    UE_LOG(LogTemp, Warning, TEXT("AirSimDataCollector8::BeginPlay()"));

    VehicleNameStd = ToStd(VehicleName);
    CameraNameStd = ToStd(CameraName);
    ImuNameStd = ToStd(ImuName);
    GtImuNameStd = ToStd(GtImuName);
    GpsNameStd = ToStd(GpsName);
    BaroNameStd = ToStd(BarometerName);
    MagNameStd = ToStd(MagnetometerName);

    bShuttingDown.store(false);
    bStopSent.store(false);
    bSimThreadDone.store(false);
    bWriterDone.store(false);
    bImageWriterDone.store(false);

    SessionDir = MakeSessionDir();
    ImageDir = FPaths::Combine(SessionDir, TEXT("images/"));

    UE_LOG(LogTemp, Warning, TEXT("Session directory: %s"), *SessionDir);

    if (!EnsureDir(SessionDir) || !EnsureDir(ImageDir)) {
        UE_LOG(LogTemp, Error, TEXT("CRITICAL: failed to create output directories."));
        return;
    }

    OpenFiles();
    CreateCalibrationFiles();
    CreateCameraImuConfigFile();
    CreateImuSettingsFile();
    CreateParametersFile();
    CopyAirSimSettingsJson();

    WriterThread = std::thread([this]() { WriterWorker(); });
    ImageWriterThread = std::thread([this]() { ImageWriterWorker(); });

    bRunSimulation.store(true);
    SimulationThread = std::thread([this]() { SimulationWorker(); });

    UE_LOG(LogTemp, Warning, TEXT("AirSimDataCollector8 started. Dataset is complete when the log says DATASET COMPLETE."));
}

void AAirSimDataCollector8::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
    UE_LOG(LogTemp, Warning, TEXT("AirSimDataCollector8 shutdown starting..."));

    bShuttingDown.store(true);
    bRunSimulation.store(false);

    // the simulation thread sends the STOP items itself when it exits; this is only a safety net
    const bool bSimJoined = JoinThreadWithTimeout(SimulationThread, bSimThreadDone, TEXT("Simulation"), 15);
    SendStopSignals();
    JoinThreadWithTimeout(WriterThread, bWriterDone, TEXT("Writer"), 30);
    JoinThreadWithTimeout(ImageWriterThread, bImageWriterDone, TEXT("ImageWriter"), 30);

    CloseFiles();

    if (AirSimClient) {
        // intentional leak: destroying the rpc client while AirSim is shutting down can dead-lock
        msr::airlib::MultirotorRpcLibClient* Leaked = AirSimClient.release();
        (void)Leaked;
        (void)bSimJoined;
    }

    UE_LOG(LogTemp, Warning, TEXT("AirSimDataCollector8 shutdown completed."));
    Super::EndPlay(EndPlayReason);
}

// ============================================================================
// Simulation thread
// ============================================================================
void AAirSimDataCollector8::SimulationWorker()
{
    FDoneGuard Guard(bSimThreadDone);

    try {
        bool bOk = ConnectAndPrepare();
        if (bOk) bOk = TakeOffAndClimb();
        if (bOk) bOk = StabilizeAndCalibrateGravitySign();
        if (bOk) RunRecording();
    }
    catch (const std::exception& e) {
        UE_LOG(LogTemp, Error, TEXT("Simulation thread aborted: %s"), UTF8_TO_TCHAR(e.what()));
    }
    catch (...) {
        UE_LOG(LogTemp, Error, TEXT("Simulation thread aborted: unknown exception"));
    }

    // leave AirSim in a sane state
    if (AirSimClient && !bShuttingDown.load()) {
        try {
            AirSimClient->moveByVelocityAsync(0.f, 0.f, 0.f, 5.0f, DrivetrainType::MaxDegreeOfFreedom,
                YawMode(true, 0.f), VehicleNameStd);
            AirSimClient->simPause(false);
        }
        catch (...) {}
    }

    SendStopSignals();   // writers flush + close the files
}

bool AAirSimDataCollector8::StepSim(double Seconds)
{
    try {
        AirSimClient->simContinueForTime(Seconds);
        return true;
    }
    catch (const std::exception& e) {
        UE_LOG(LogTemp, Error, TEXT("simContinueForTime failed: %s"), UTF8_TO_TCHAR(e.what()));
        return false;
    }
}

bool AAirSimDataCollector8::ConnectAndPrepare()
{
    const std::string Ip = ToStd(RpcAddress);
    const int Port = RpcPort > 0 ? RpcPort : 41451;
    UE_LOG(LogTemp, Warning, TEXT("Connecting to AirSim at %s:%d ..."), *RpcAddress, Port);

    AirSimClient = std::make_unique<MultirotorRpcLibClient>(Ip, static_cast<uint16_t>(Port), 30.0f);

    bool bConnected = false;
    for (int i = 0; i < 120 && bRunSimulation.load(); ++i) {
        try {
            if (AirSimClient->ping()) { bConnected = true; break; }
        }
        catch (const std::exception&) {}
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    if (!bConnected) {
        UE_LOG(LogTemp, Error, TEXT("Could not connect to AirSim."));
        return false;
    }

    AirSimClient->reset();   // clean start: vehicle at start pose, sensors reset
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    AirSimClient->enableApiControl(true, VehicleNameStd);
    AirSimClient->armDisarm(true, VehicleNameStd);

    if (bEnableTimeOfDay) {
        try {
            const std::string TimeStr = ToStd(TimeOfDayString);
            AirSimClient->simSetTimeOfDay(true, TimeStr, false, CelestialClockSpeed, 60.0f, true);
            UE_LOG(LogTemp, Warning, TEXT("Time of day set to %s"), *TimeOfDayString);
        }
        catch (const std::exception& e) {
            UE_LOG(LogTemp, Warning, TEXT("Time of day not available: %s"), UTF8_TO_TCHAR(e.what()));
        }
    }

    AirSimClient->simPause(true);   // from now on time only advances in StepSim()
    UE_LOG(LogTemp, Warning, TEXT("Connected. Simulation paused (step mode)."));
    return bRunSimulation.load();
}

bool AAirSimDataCollector8::TakeOffAndClimb()
{
    // ---- take off ----------------------------------------------------------
    UE_LOG(LogTemp, Warning, TEXT("Take-off..."));
    AirSimClient->takeoffAsync(15.0f, VehicleNameStd);

    double Elapsed = 0.0;
    while (bRunSimulation.load() && Elapsed < 20.0) {
        if (!StepSim(0.05)) return false;
        Elapsed += 0.05;
        const auto Gt = AirSimClient->simGetGroundTruthKinematics(VehicleNameStd);
        if (Gt.pose.position.z() < -2.0f) break;
    }

    // ---- climb to TargetAltitude (velocity P-controller, no timing tricks) --
    UE_LOG(LogTemp, Warning, TEXT("Climbing to %.1f m..."), TargetAltitude);
    const double ZTarget = -static_cast<double>(TargetAltitude);   // NED: up is negative
    Elapsed = 0.0;
    bool bReached = false;
    while (bRunSimulation.load() && Elapsed < 150.0) {
        const auto Gt = AirSimClient->simGetGroundTruthKinematics(VehicleNameStd);
        const double Z = Gt.pose.position.z();
        const double Err = ZTarget - Z;
        if (std::fabs(Err) < 0.3 && std::fabs(Gt.twist.linear.z()) < 0.3) { bReached = true; break; }

        const double Vz = ClampD(0.8 * Err, -static_cast<double>(ClimbSpeed), static_cast<double>(ClimbSpeed));
        AirSimClient->moveByVelocityAsync(0.f, 0.f, static_cast<float>(Vz), 1.0f,
            DrivetrainType::MaxDegreeOfFreedom, YawMode(true, 0.f), VehicleNameStd);
        if (!StepSim(0.1)) return false;
        Elapsed += 0.1;
    }

    if (!bReached) {
        UE_LOG(LogTemp, Error, TEXT("Did not reach target altitude (check PlayerStart / collisions)."));
        return false;
    }
    UE_LOG(LogTemp, Warning, TEXT("Altitude reached."));
    return bRunSimulation.load();
}

bool AAirSimDataCollector8::StabilizeAndCalibrateGravitySign()
{
    // hover 3 s, then average the accelerometer z for 1 s.
    // In AirSim's FRD body frame a correct accelerometer reads about -9.8 on z at hover.
    // If this build reports +9.8, the sign of the whole accelerometer vector is flipped and we fix it
    // here (otherwise accelerometer and camera/gyro are inconsistent and VIO cannot initialise).
    UE_LOG(LogTemp, Warning, TEXT("Stabilising in hover..."));
    for (int i = 0; i < 60 && bRunSimulation.load(); ++i) {
        if ((i % 10) == 0) {
            AirSimClient->moveByVelocityAsync(0.f, 0.f, 0.f, 1.0f, DrivetrainType::MaxDegreeOfFreedom,
                YawMode(true, 0.f), VehicleNameStd);
        }
        if (!StepSim(0.05)) return false;
    }

    double SumAz = 0.0;
    int N = 0;
    for (int i = 0; i < 100 && bRunSimulation.load(); ++i) {
        if ((i % 20) == 0) {
            AirSimClient->moveByVelocityAsync(0.f, 0.f, 0.f, 1.0f, DrivetrainType::MaxDegreeOfFreedom,
                YawMode(true, 0.f), VehicleNameStd);
        }
        if (!StepSim(0.01)) return false;
        const auto D = AirSimClient->getImuData(ImuNameStd, VehicleNameStd);
        SumAz += D.linear_acceleration.z();
        ++N;
    }
    const double MeanAz = N > 0 ? SumAz / N : 0.0;
    AccelSign = (MeanAz > 3.0) ? -1.0 : 1.0;
    UE_LOG(LogTemp, Warning, TEXT("Hover accel z mean = %.3f m/s^2 -> accel sign factor = %.0f %s"),
        MeanAz, AccelSign,
        AccelSign < 0 ? TEXT("(AirSim reported +g: accelerometer FLIPPED in the log files)") : TEXT("(OK, FRD specific force)"));
    if (std::fabs(MeanAz) < 3.0) {
        UE_LOG(LogTemp, Warning, TEXT("Hover accel z is not close to +-9.8; check the IMU sensor in settings.json"));
    }
    return bRunSimulation.load();
}

// ============================================================================
// Recording loop
// ============================================================================
double AAirSimDataCollector8::WarpedPhase(double T) const
{
    // path phase u in [0,1]: speed ramps up from 0 (constant acceleration), then is modulated sinusoidally
    const double Dur = std::max(5.0, static_cast<double>(DatasetDurationSec));
    const double Tr = ClampD(static_cast<double>(RampTimeSec), 0.5, 0.4 * Dur);
    double Tau = (T < Tr) ? (T * T / (2.0 * Tr)) : (T - 0.5 * Tr);
    const double Tm = std::max(1.0, static_cast<double>(SpeedModPeriod));
    const double K = ClampD(static_cast<double>(SpeedModDepth), 0.0, 0.8);
    Tau += K * Tm / (2.0 * kPi) * std::sin(2.0 * kPi * Tau / Tm);
    return Tau / (Dur - 0.5 * Tr);
}

void AAirSimDataCollector8::TrajectoryLocal(double T, double& X, double& Y, double& H) const
{
    const double u = WarpedPhase(T);
    const double S = std::max(0.1, static_cast<double>(PathScale));
    const double TwoPi = 2.0 * kPi;

    if (Trajectory == 2) {
        // two rounded-square loops joined at the start point (tangent, both leave heading +x):
        // loop A to the left in a plane tilted by Tilt (h = Tilt * (-y)), loop B to the right at constant altitude
        const double R = 14.0 * S, Eps = 0.10, Tilt = 0.30;
        const bool bB = (u >= 0.5);
        const double Th = TwoPi * (bB ? (u - 0.5) * 2.0 : u * 2.0);
        const double F = (std::sin(Th) - Eps * std::sin(3.0 * Th)) / (1.0 + Eps);
        const double G = (std::cos(Th) + Eps * std::cos(3.0 * Th)) / (1.0 + Eps);
        X = R * F;
        if (!bB) { Y = -R + R * G; H = Tilt * R * (1.0 - G); }
        else { Y = R - R * G;  H = 0.0; }
    }
    else if (Trajectory == 3) {
        // ellipse (a along x, b along y) through the start point, in a tilted plane: h = Tilt * (-y)
        const double A = 35.0 * S, B = 18.0 * S, Tilt = 0.30;
        const double Th = TwoPi * u;
        X = A * std::sin(Th);
        Y = -B + B * std::cos(Th);
        H = Tilt * B * (1.0 - std::cos(Th));
    }
    else {
        // S-curve: smooth lateral shift to the right while moving forward; staircase altitude
        const double L = 170.0 * S, W = 45.0 * S, Hs = 10.0;
        X = L * u;
        Y = W * SmoothStep01(u);
        H = Hs * (0.5 * SmoothStep01((u - 0.05) / 0.22) + 0.5 * SmoothStep01((u - 0.50) / 0.22));
    }
}

void AAirSimDataCollector8::SendControl(double T, double CtrlDt)
{
    // desired local position and (numerical) velocity
    double X, Y, H;
    TrajectoryLocal(T, X, Y, H);
    const double Ta = std::max(0.0, T - 0.02), Tb = T + 0.02;
    double Xa, Ya, Ha, Xb, Yb, Hb;
    TrajectoryLocal(Ta, Xa, Ya, Ha);
    TrajectoryLocal(Tb, Xb, Yb, Hb);
    const double Vx = (Xb - Xa) / (Tb - Ta), Vy = (Yb - Ya) / (Tb - Ta), Vh = (Hb - Ha) / (Tb - Ta);

    // direction of travel (look-ahead 0.3 s so it is defined even at zero speed) -> unwrapped path heading
    double Xl, Yl, Hl;
    TrajectoryLocal(T + 0.3, Xl, Yl, Hl);
    const double Raw = std::atan2(Yl - Y, Xl - X);
    if (!bCtrlInit) { PathHeadingUnwrapped = Raw; PathHeadingRawPrev = Raw; }
    else { PathHeadingUnwrapped += WrapPi(Raw - PathHeadingRawPrev); PathHeadingRawPrev = Raw; }

    const double Gain = (Trajectory == 1) ? 1.0 : ClampD(static_cast<double>(YawFollowGain), 0.0, 1.0);
    const double PsiDes = PsiStart + Gain * PathHeadingUnwrapped;
    const double PsiDotFF = bCtrlInit ? (PsiDes - PrevPsiDes) / std::max(1e-3, CtrlDt) : 0.0;
    PrevPsiDes = PsiDes;
    bCtrlInit = true;

    // local -> world NED (rotate by the start heading, h up = -z)
    const double C = std::cos(PsiStart), Sn = std::sin(PsiStart);
    const double PdX = XStart + C * X - Sn * Y;
    const double PdY = YStart + Sn * X + C * Y;
    const double PdZ = ZStart - H;
    const double VwX = C * Vx - Sn * Vy, VwY = Sn * Vx + C * Vy, VwZ = -Vh;

    const auto Gt = AirSimClient->simGetGroundTruthKinematics(VehicleNameStd);
    const double Psi = YawFromQuat(Gt.pose.orientation);

    const double Kp = 0.8;
    double Cx = VwX + Kp * (PdX - Gt.pose.position.x());
    double Cy = VwY + Kp * (PdY - Gt.pose.position.y());
    double Cz = ClampD(VwZ + Kp * (PdZ - Gt.pose.position.z()), -2.5, 2.5);
    const double Sh = std::sqrt(Cx * Cx + Cy * Cy);
    if (Sh > 8.0) { Cx *= 8.0 / Sh; Cy *= 8.0 / Sh; }

    const double YawRate = ClampD(PsiDotFF + 1.0 * WrapPi(PsiDes - Psi), -0.35, 0.35);   // rad/s, gentle

    AirSimClient->moveByVelocityAsync(
        static_cast<float>(Cx), static_cast<float>(Cy), static_cast<float>(Cz), 0.5f,
        DrivetrainType::MaxDegreeOfFreedom,
        YawMode(true, static_cast<float>(YawRate * 180.0 / kPi)),   // yaw RATE in deg/s
        VehicleNameStd);
}

void AAirSimDataCollector8::RunRecording()
{
    const int Base = std::max(1, static_cast<int>(BaseRateHz));
    const double Dt = 1.0 / Base;

    auto DivFor = [&](float Hz) -> int {
        const double Ratio = static_cast<double>(Base) / std::max(0.01, static_cast<double>(Hz));
        const int D = std::max(1, static_cast<int>(std::lround(Ratio)));
        if (std::fabs(Ratio - D) > 1e-6) {
            UE_LOG(LogTemp, Warning, TEXT("Rate %.2f Hz does not divide BaseRateHz=%d; using %.3f Hz instead"),
                Hz, Base, static_cast<double>(Base) / D);
        }
        return D;
        };

    const int ImuDiv = DivFor(ImuHz);
    const int CamDiv = DivFor(CameraHz);
    const int GpsDiv = DivFor(GpsHz);
    const int GtDiv = DivFor(GroundTruthHz);
    const int BaroDiv = DivFor(BarometerHz);
    const int MagDiv = DivFor(MagnetometerHz);
    const int CtrlDiv = DivFor(ControlHz);
    const double CtrlDt = CtrlDiv * Dt;

    const int64_t TotalSteps = static_cast<int64_t>(std::llround(static_cast<double>(DatasetDurationSec) * Base));

    // control state starts from the current hover
    {
        const auto Gt = AirSimClient->simGetGroundTruthKinematics(VehicleNameStd);
        PsiStart = YawFromQuat(Gt.pose.orientation);
        XStart = Gt.pose.position.x();
        YStart = Gt.pose.position.y();
        ZStart = Gt.pose.position.z();
        bCtrlInit = false;
        UE_LOG(LogTemp, Warning, TEXT("FLYING TRAJECTORY %d (scale %.2f)"), static_cast<int>(Trajectory), PathScale);
        UE_LOG(LogTemp, Warning, TEXT("Recording start pose: (%.2f, %.2f, %.2f) yaw %.1f deg"),
            Gt.pose.position.x(), Gt.pose.position.y(), Gt.pose.position.z(), PsiStart * 180.0 / kPi);
    }

    UE_LOG(LogTemp, Warning, TEXT("=== RECORDING: %.1f s, base %d Hz, IMU %d Hz, camera %d Hz ==="),
        DatasetDurationSec, Base, Base / ImuDiv, Base / CamDiv);

    bool bAborted = false;
    int64_t K = 1;
    for (; K <= TotalSteps; ++K) {
        if (!bRunSimulation.load() || bShuttingDown.load()) { bAborted = true; break; }

        const double T = static_cast<double>(K - 1) * Dt;

        if (((K - 1) % CtrlDiv) == 0) {
            SendControl(T, CtrlDt);
        }

        if (!StepSim(Dt)) { bAborted = true; break; }

        // --- IMU (+ noise-free IMU) --------------------------------------
        if ((K % ImuDiv) == 0) {
            if (CaptureIMU()) {
                CaptureGtImu(CurrentStampNs);
            }
        }

        // --- others ------------------------------------------------------
        if ((K % GtDiv) == 0 && CurrentStampNs > 0) CaptureGroundTruthPose(CurrentStampNs);
        if ((K % GpsDiv) == 0) CaptureGPS();
        if ((K % BaroDiv) == 0) CaptureBarometer();
        if (bLogMagnetometer && (K % MagDiv) == 0) CaptureMagnetometer();
        if ((K % CamDiv) == 0) CaptureImage();   // first image at step CamDiv -> IMU data exists before it

        // --- safety: stop if we hit something (terrain, tree ...) --------
        if ((K % Base) == 0) {
            try {
                if (AirSimClient->simGetCollisionInfo(VehicleNameStd).has_collided) {
                    UE_LOG(LogTemp, Error, TEXT("COLLISION at t=%.1f s. Dataset stopped (move PlayerStart / change heading)."),
                        static_cast<double>(K) * Dt);
                    bAborted = true;
                    break;
                }
            }
            catch (...) {}
        }

        if ((K % (Base * 5)) == 0) {
            const auto Gt = AirSimClient->simGetGroundTruthKinematics(VehicleNameStd);
            UE_LOG(LogTemp, Log, TEXT("t=%.0f s | pos (%.1f, %.1f, %.1f) | speed %.2f m/s | IMU %llu | img %llu"),
                static_cast<double>(K) * Dt,
                Gt.pose.position.x(), Gt.pose.position.y(), Gt.pose.position.z(),
                std::sqrt(Gt.twist.linear.x() * Gt.twist.linear.x() + Gt.twist.linear.y() * Gt.twist.linear.y()
                    + Gt.twist.linear.z() * Gt.twist.linear.z()),
                static_cast<unsigned long long>(ImuWritten), static_cast<unsigned long long>(ImagesCaptured));
        }
    }

    UE_LOG(LogTemp, Warning, TEXT("-------------------------------------------------"));
    UE_LOG(LogTemp, Warning, TEXT("%s"), bAborted ? TEXT("DATASET ABORTED (incomplete)") : TEXT("DATASET COMPLETE"));
    UE_LOG(LogTemp, Warning, TEXT("IMU %llu | GT pose %llu | images %llu | GPS %llu | baro %llu | duplicate IMU polls %llu"),
        static_cast<unsigned long long>(ImuWritten), static_cast<unsigned long long>(GtPoseWritten),
        static_cast<unsigned long long>(ImagesCaptured), static_cast<unsigned long long>(GpsWritten),
        static_cast<unsigned long long>(BaroWritten), static_cast<unsigned long long>(ImuDuplicates));
    if (ImuDuplicates > 0) {
        UE_LOG(LogTemp, Warning, TEXT("Some IMU polls returned an unchanged sample (sensor slower than %d Hz); lower ImuHz/BaseRateHz."), Base / ImuDiv);
    }
    UE_LOG(LogTemp, Warning, TEXT("Files: %s"), *SessionDir);
    UE_LOG(LogTemp, Warning, TEXT("You can stop Play now."));
    UE_LOG(LogTemp, Warning, TEXT("-------------------------------------------------"));
}

// ============================================================================
// Sensor capture
// ============================================================================
bool AAirSimDataCollector8::CaptureIMU()
{
    try {
        const auto D = AirSimClient->getImuData(ImuNameStd, VehicleNameStd);
        const uint64_t Ts = static_cast<uint64_t>(D.time_stamp);
        if (Ts == 0 || Ts <= LastImuTimestampNs) {
            ++ImuDuplicates;
            return false;
        }
        LastImuTimestampNs = Ts;
        CurrentStampNs = Ts;

        char Buf[256];
        const int Len = std::snprintf(Buf, sizeof(Buf), "%llu %.9f %.9f %.9f %.9f %.9f %.9f\n",
            static_cast<unsigned long long>(Ts),
            static_cast<double>(D.angular_velocity.x()), static_cast<double>(D.angular_velocity.y()), static_cast<double>(D.angular_velocity.z()),
            AccelSign * D.linear_acceleration.x(), AccelSign * D.linear_acceleration.y(), AccelSign * D.linear_acceleration.z());
        PushLog(ELogKind3::IMU, Buf, Len);
        ++ImuWritten;
        return true;
    }
    catch (const std::exception& e) {
        static int Errs = 0;
        if (++Errs <= 5) UE_LOG(LogTemp, Warning, TEXT("IMU capture error: %s"), UTF8_TO_TCHAR(e.what()));
        return false;
    }
}

void AAirSimDataCollector8::CaptureGtImu(uint64_t TimestampNs)
{
    double W[3] = { 0, 0, 0 };
    double A[3] = { 0, 0, 0 };
    bool bOk = false;

    if (!bGtImuFromKinematics) {
        try {
            const auto D = AirSimClient->getImuData(GtImuNameStd, VehicleNameStd);
            W[0] = D.angular_velocity.x(); W[1] = D.angular_velocity.y(); W[2] = D.angular_velocity.z();
            A[0] = AccelSign * D.linear_acceleration.x();
            A[1] = AccelSign * D.linear_acceleration.y();
            A[2] = AccelSign * D.linear_acceleration.z();
            bOk = true;
        }
        catch (const std::exception& e) {
            bGtImuFromKinematics = true;
            UE_LOG(LogTemp, Warning, TEXT("IMU sensor '%s' not available (%s). Falling back to noise-free IMU computed from ground-truth kinematics."),
                *GtImuName, UTF8_TO_TCHAR(e.what()));
        }
    }

    if (!bOk) {
        try {
            const auto Kin = AirSimClient->simGetGroundTruthKinematics(VehicleNameStd);
            const Vector3r Gravity(0.f, 0.f, static_cast<float>(kG));
            const Vector3r AccWorld = Kin.accelerations.linear - Gravity;                 // specific force, world (NED)
            const Vector3r AccBody = Kin.pose.orientation.conjugate()._transformVector(AccWorld);
            W[0] = Kin.twist.angular.x(); W[1] = Kin.twist.angular.y(); W[2] = Kin.twist.angular.z();   // body frame
            A[0] = AccBody.x(); A[1] = AccBody.y(); A[2] = AccBody.z();
            bOk = true;
        }
        catch (const std::exception& e) {
            if (!bGtImuWarned) { bGtImuWarned = true; UE_LOG(LogTemp, Warning, TEXT("GT IMU failed: %s"), UTF8_TO_TCHAR(e.what())); }
            return;
        }
    }

    char Buf[256];
    const int Len = std::snprintf(Buf, sizeof(Buf), "%llu %.9f %.9f %.9f %.9f %.9f %.9f\n",
        static_cast<unsigned long long>(TimestampNs), W[0], W[1], W[2], A[0], A[1], A[2]);
    PushLog(ELogKind3::GT_IMU, Buf, Len);
}

void AAirSimDataCollector8::CaptureGroundTruthPose(uint64_t TimestampNs)
{
    try {
        const auto Kin = AirSimClient->simGetGroundTruthKinematics(VehicleNameStd);
        const auto& P = Kin.pose.position;
        const auto& Q = Kin.pose.orientation;
        char Buf[320];
        // TUM format: t[s] tx ty tz qx qy qz qw   (body FRD frame in the NED world frame of the start pose)
        const int Len = std::snprintf(Buf, sizeof(Buf), "%s %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n",
            NsToSecString(TimestampNs).c_str(),
            static_cast<double>(P.x()), static_cast<double>(P.y()), static_cast<double>(P.z()),
            static_cast<double>(Q.x()), static_cast<double>(Q.y()), static_cast<double>(Q.z()), static_cast<double>(Q.w()));
        PushLog(ELogKind3::GT_POSE, Buf, Len);
        ++GtPoseWritten;
    }
    catch (...) {}
}

void AAirSimDataCollector8::CaptureGPS()
{
    try {
        const auto G = AirSimClient->getGpsData(GpsNameStd, VehicleNameStd);
        const uint64_t Ts = static_cast<uint64_t>(G.time_stamp);
        if (Ts == 0 || Ts <= LastGpsTimestampNs) return;
        LastGpsTimestampNs = Ts;

        char Buf[256];
        const int Len = std::snprintf(Buf, sizeof(Buf), "%llu %.10f %.10f %.6f\n",
            static_cast<unsigned long long>(Ts),
            G.gnss.geo_point.latitude, G.gnss.geo_point.longitude, static_cast<double>(G.gnss.geo_point.altitude));
        PushLog(ELogKind3::GPS, Buf, Len);
        ++GpsWritten;
    }
    catch (const std::exception& e) {
        if (!bGpsWarned) { bGpsWarned = true; UE_LOG(LogTemp, Warning, TEXT("GPS capture error: %s"), UTF8_TO_TCHAR(e.what())); }
    }
}

void AAirSimDataCollector8::CaptureBarometer()
{
    try {
        const auto B = AirSimClient->getBarometerData(BaroNameStd, VehicleNameStd);
        const uint64_t Ts = static_cast<uint64_t>(B.time_stamp);
        if (Ts == 0 || Ts <= LastBaroTimestampNs) return;
        LastBaroTimestampNs = Ts;

        char Buf[160];
        const int Len = std::snprintf(Buf, sizeof(Buf), "%llu %.6f %.3f\n",
            static_cast<unsigned long long>(Ts),
            static_cast<double>(B.altitude), static_cast<double>(B.pressure));
        PushLog(ELogKind3::BAROMETER, Buf, Len);
        ++BaroWritten;
    }
    catch (const std::exception& e) {
        if (!bBaroWarned) { bBaroWarned = true; UE_LOG(LogTemp, Warning, TEXT("Barometer capture error: %s"), UTF8_TO_TCHAR(e.what())); }
    }
}

void AAirSimDataCollector8::CaptureMagnetometer()
{
    try {
        const auto M = AirSimClient->getMagnetometerData(MagNameStd, VehicleNameStd);
        const uint64_t Ts = static_cast<uint64_t>(M.time_stamp);
        if (Ts == 0 || Ts <= LastMagTimestampNs) return;
        LastMagTimestampNs = Ts;

        double Heading = std::atan2(static_cast<double>(M.magnetic_field_body.y()), static_cast<double>(M.magnetic_field_body.x())) * 180.0 / kPi;
        if (Heading < 0.0) Heading += 360.0;

        char Buf[128];
        const int Len = std::snprintf(Buf, sizeof(Buf), "%llu %.6f\n", static_cast<unsigned long long>(Ts), Heading);
        PushLog(ELogKind3::MAGNETOMETER, Buf, Len);
    }
    catch (const std::exception& e) {
        if (!bMagWarned) { bMagWarned = true; UE_LOG(LogTemp, Warning, TEXT("Magnetometer capture error: %s"), UTF8_TO_TCHAR(e.what())); }
    }
}

void AAirSimDataCollector8::CaptureImage()
{
    try {
        std::vector<ImageCaptureBase::ImageRequest> Request = {
            ImageCaptureBase::ImageRequest(CameraNameStd, ImageCaptureBase::ImageType::Scene, false, true)   // PNG
        };
        const auto Responses = AirSimClient->simGetImages(Request, VehicleNameStd);
        if (Responses.empty() || Responses[0].image_data_uint8.empty()) {
            static int Errs = 0;
            if (++Errs <= 5) UE_LOG(LogTemp, Warning, TEXT("Empty image for camera '%s' (check CameraName / settings.json)"), *CameraName);
            return;
        }

        const uint64_t Ts = (Responses[0].time_stamp > 0) ? static_cast<uint64_t>(Responses[0].time_stamp) : CurrentStampNs;

        FImageItem3 Item;
        Item.ImageBytes = Responses[0].image_data_uint8;
        Item.ImageFilename = std::to_string(Ts) + ".png";
        Item.timestamp_ns = Ts;

        // blocking push: images are never dropped
        {
            std::unique_lock<std::mutex> Lock(ImageQueueMutex);
            ImageQueueSpaceCv.wait(Lock, [this] { return ImageQueue.size() < MAX_IMAGE_QUEUE_SIZE || bShuttingDown.load(); });
            if (bShuttingDown.load()) return;
            ImageQueue.push(std::move(Item));
        }
        ImageQueueCv.notify_one();

        // times.txt: filename(no extension)  timestamp[s]  exposure[ms]
        char Buf[128];
        const int Len = std::snprintf(Buf, sizeof(Buf), "%llu %s 0.0\n",
            static_cast<unsigned long long>(Ts), NsToSecString(Ts).c_str());
        PushLog(ELogKind3::TIMES, Buf, Len);
        ++ImagesCaptured;
    }
    catch (const std::exception& e) {
        static int Errs = 0;
        if (++Errs <= 5) UE_LOG(LogTemp, Warning, TEXT("Image capture error: %s"), UTF8_TO_TCHAR(e.what()));
    }
}

// ============================================================================
// Queues and writer threads
// ============================================================================
void AAirSimDataCollector8::PushLog(ELogKind3 Kind, const char* Data, int Len)
{
    if (Len <= 0) return;
    {
        std::unique_lock<std::mutex> Lock(LogQueueMutex);
        LogQueueSpaceCv.wait(Lock, [this] { return LogQueue.size() < MAX_LOG_QUEUE_SIZE || bShuttingDown.load(); });
        if (bShuttingDown.load()) return;
        FLogItem3 Item(Kind);
        Item.Line.assign(Data, static_cast<size_t>(Len));
        LogQueue.push(std::move(Item));
    }
    LogQueueCv.notify_one();
}

void AAirSimDataCollector8::SendStopSignals()
{
    if (bStopSent.exchange(true)) return;
    {
        std::lock_guard<std::mutex> Lock(LogQueueMutex);
        LogQueue.push(FLogItem3(ELogKind3::STOP));
    }
    LogQueueCv.notify_all();
    {
        std::lock_guard<std::mutex> Lock(ImageQueueMutex);
        FImageItem3 Stop;
        Stop.IsStop = true;
        ImageQueue.push(std::move(Stop));
    }
    ImageQueueCv.notify_all();
}

void AAirSimDataCollector8::WriterWorker()
{
    FDoneGuard Guard(bWriterDone);
    uint64_t Count = 0;

    for (;;) {
        FLogItem3 Item;
        {
            std::unique_lock<std::mutex> Lock(LogQueueMutex);
            LogQueueCv.wait(Lock, [this] { return !LogQueue.empty(); });
            Item = std::move(LogQueue.front());
            LogQueue.pop();
        }
        LogQueueSpaceCv.notify_one();

        if (Item.Kind == ELogKind3::STOP) break;

        std::ofstream* F = nullptr;
        switch (Item.Kind) {
        case ELogKind3::IMU:          F = ImuFile.get(); break;
        case ELogKind3::GPS:          F = GpsFile.get(); break;
        case ELogKind3::GT_IMU:       F = GtImuFile.get(); break;
        case ELogKind3::GT_POSE:      F = GtPoseFile.get(); break;
        case ELogKind3::TIMES:        F = TimesFile.get(); break;
        case ELogKind3::BAROMETER:    F = BarometerFile.get(); break;
        case ELogKind3::MAGNETOMETER: F = MagnetometerFile.get(); break;
        default: break;
        }
        if (F && F->is_open()) (*F) << Item.Line;

        if ((++Count % 3000) == 0) FlushFiles();
    }

    FlushFiles();
    CloseFiles();
    UE_LOG(LogTemp, Warning, TEXT("Writer thread finished: all text files flushed and closed."));
}

void AAirSimDataCollector8::ImageWriterWorker()
{
    FDoneGuard Guard(bImageWriterDone);
    uint64_t Written = 0, Errors = 0;

    for (;;) {
        FImageItem3 Item;
        {
            std::unique_lock<std::mutex> Lock(ImageQueueMutex);
            ImageQueueCv.wait(Lock, [this] { return !ImageQueue.empty(); });
            Item = std::move(ImageQueue.front());
            ImageQueue.pop();
        }
        ImageQueueSpaceCv.notify_one();

        if (Item.IsStop) break;

        if (!Item.ImageBytes.empty()) {
            const FString Path = ImageDir + FString(UTF8_TO_TCHAR(Item.ImageFilename.c_str()));
            if (WriteImageFile(Path, Item.ImageBytes)) ++Written; else ++Errors;
        }
    }

    UE_LOG(LogTemp, Warning, TEXT("Image writer finished: %llu images written, %llu errors."),
        static_cast<unsigned long long>(Written), static_cast<unsigned long long>(Errors));
}

bool AAirSimDataCollector8::WriteImageFile(const FString& FilePath, const std::vector<uint8_t>& ImageData)
{
    IPlatformFile& PlatformFile = FPlatformFileManager::Get().GetPlatformFile();
    TUniquePtr<IFileHandle> Handle(PlatformFile.OpenWrite(*FilePath));
    if (!Handle.IsValid()) return false;
    const bool bOk = Handle->Write(ImageData.data(), static_cast<int64>(ImageData.size()));
    Handle->Flush();
    return bOk;
}

bool AAirSimDataCollector8::JoinThreadWithTimeout(std::thread& Thread, const std::atomic<bool>& DoneFlag, const TCHAR* Name, int TimeoutSec)
{
    if (!Thread.joinable()) return true;

    const auto Deadline = std::chrono::steady_clock::now() + std::chrono::seconds(TimeoutSec);
    while (!DoneFlag.load() && std::chrono::steady_clock::now() < Deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    if (DoneFlag.load()) {
        Thread.join();
        UE_LOG(LogTemp, Log, TEXT("Thread %s joined"), Name);
        return true;
    }
    UE_LOG(LogTemp, Error, TEXT("Thread %s did not stop within %d s - detaching"), Name, TimeoutSec);
    Thread.detach();
    return false;
}

// ============================================================================
// Files
// ============================================================================
FString AAirSimDataCollector8::MakeSessionDir() const
{
    const FDateTime Now = FDateTime::Now();
    return FPaths::Combine(OutputBaseDir, Now.ToString(TEXT("%Y%m%d_%H%M%S"))) + FString::Printf(TEXT("_traj%d/"), static_cast<int>(Trajectory));
}

bool AAirSimDataCollector8::EnsureDir(const FString& Path) const
{
    IPlatformFile& PlatformFile = FPlatformFileManager::Get().GetPlatformFile();
    if (PlatformFile.DirectoryExists(*Path)) return true;
    return PlatformFile.CreateDirectoryTree(*Path);
}

void AAirSimDataCollector8::OpenFiles()
{
    // binary mode -> plain "\n" line endings (no CRLF), friendly for Linux tools such as DM-VIO
    auto Open = [this](std::unique_ptr<std::ofstream>& F, const TCHAR* Name, const char* Header) {
        F = std::make_unique<std::ofstream>(ToStd(SessionDir + Name), std::ios::out | std::ios::binary);
        if (F && F->is_open()) (*F) << Header;
        else UE_LOG(LogTemp, Error, TEXT("Could not open %s"), Name);
        };

    Open(ImuFile, TEXT("imu.txt"), "# timestamp[ns] w.x w.y w.z a.x a.y a.z   (body FRD; rad/s, m/s^2 specific force)\n");
    Open(GtImuFile, TEXT("gt_imu.txt"), "# timestamp[ns] w.x w.y w.z a.x a.y a.z   (noise-free IMU, same format as imu.txt)\n");
    Open(GpsFile, TEXT("gps.txt"), "# timestamp[ns] lat long alt\n");
    Open(GtPoseFile, TEXT("gt_pose.txt"), "# timestamp[s] tx ty tz qx qy qz qw   (ground truth, body FRD in NED world)\n");
    Open(TimesFile, TEXT("times.txt"), "# filename timestamp[s] [exposuretime[ms]]\n");
    Open(BarometerFile, TEXT("barometer.txt"), "# timestamp[ns] altitude[m] pressure[Pa]\n");
    if (bLogMagnetometer) Open(MagnetometerFile, TEXT("magnetometer.txt"), "# timestamp[ns] heading_degrees\n");
}

void AAirSimDataCollector8::FlushFiles()
{
    if (ImuFile && ImuFile->is_open()) ImuFile->flush();
    if (GpsFile && GpsFile->is_open()) GpsFile->flush();
    if (GtImuFile && GtImuFile->is_open()) GtImuFile->flush();
    if (GtPoseFile && GtPoseFile->is_open()) GtPoseFile->flush();
    if (TimesFile && TimesFile->is_open()) TimesFile->flush();
    if (BarometerFile && BarometerFile->is_open()) BarometerFile->flush();
    if (MagnetometerFile && MagnetometerFile->is_open()) MagnetometerFile->flush();
}

void AAirSimDataCollector8::CloseFiles()
{
    if (ImuFile && ImuFile->is_open()) ImuFile->close();
    if (GpsFile && GpsFile->is_open()) GpsFile->close();
    if (GtImuFile && GtImuFile->is_open()) GtImuFile->close();
    if (GtPoseFile && GtPoseFile->is_open()) GtPoseFile->close();
    if (TimesFile && TimesFile->is_open()) TimesFile->close();
    if (BarometerFile && BarometerFile->is_open()) BarometerFile->close();
    if (MagnetometerFile && MagnetometerFile->is_open()) MagnetometerFile->close();
}

void AAirSimDataCollector8::CreateCalibrationFiles()
{
    // DM-VIO / DSO "Pinhole" format with intrinsics relative to the image size
    const double W = ImageWidth, H = ImageHeight;
    const double FocalPx = (W / 2.0) / std::tan(static_cast<double>(CameraFovDeg) * kPi / 180.0 / 2.0);

    std::ofstream F(ToStd(SessionDir + TEXT("calib.txt")), std::ios::out | std::ios::binary);
    if (!F.is_open()) return;
    F << std::fixed << std::setprecision(8);
    F << "Pinhole " << FocalPx / W << " " << FocalPx / H << " " << 0.5 << " " << 0.5 << " 0\n";
    F << ImageWidth << " " << ImageHeight << "\n";
    F << "none\n";
    F << ImageWidth << " " << ImageHeight << "\n";
}

void AAirSimDataCollector8::CreateCameraImuConfigFile()
{
    const double W = ImageWidth, H = ImageHeight;
    const double FocalPx = (W / 2.0) / std::tan(static_cast<double>(CameraFovDeg) * kPi / 180.0 / 2.0);

    // IMU/body frame: FRD (x forward, y right, z down). Camera frame: optical (x right, y down, z forward).
    //   cam_x = imu_y,  cam_y = imu_z,  cam_z = imu_x
    // Camera sits CameraOffsetX metres in front of the IMU:  t_cam_imu = -R * [off 0 0]^T = [0 0 -off]
    const double Off = CameraOffsetX;

    std::ofstream F(ToStd(SessionDir + TEXT("camchain.yaml")), std::ios::out | std::ios::binary);
    if (!F.is_open()) return;
    F << std::fixed << std::setprecision(6);
    F << "cam0:\n";
    F << "  T_cam_imu:\n";
    F << "  - [0.0, 1.0, 0.0, 0.0]\n";
    F << "  - [0.0, 0.0, 1.0, 0.0]\n";
    F << "  - [1.0, 0.0, 0.0, " << -Off << "]\n";
    F << "  - [0.0, 0.0, 0.0, 1.0]\n";
    F << "  cam_overlaps: []\n";
    F << "  camera_model: pinhole\n";
    F << "  distortion_coeffs: [0.0, 0.0, 0.0, 0.0]\n";
    F << "  distortion_model: radial-tangential\n";
    F << "  intrinsics: [" << FocalPx << ", " << FocalPx << ", " << W / 2.0 << ", " << H / 2.0 << "]\n";
    F << "  resolution: [" << ImageWidth << ", " << ImageHeight << "]\n";
    F << "  rostopic: /" << ToStd(CameraName) << "/image_raw\n";
}

void AAirSimDataCollector8::CreateImuSettingsFile()
{
    // continuous-time noise densities derived from the AirSim "Imu" sensor parameters
    const double ArwRad = static_cast<double>(ImuAngularRandomWalk) * (kPi / 180.0) / 60.0;                  // rad/sqrt(s)
    const double GyroBiasRad = static_cast<double>(ImuGyroBiasStability) * (kPi / 180.0) / 3600.0;            // rad/s
    const double GyroRw = GyroBiasRad / std::sqrt(std::max(1.0, static_cast<double>(ImuGyroBiasTau)));       // rad/s/sqrt(s)
    const double VrwSi = static_cast<double>(ImuVelocityRandomWalk) * 1e-3 * kG;                              // m/s^2/sqrt(Hz)
    const double AccBias = static_cast<double>(ImuAccelBiasStability) * 1e-6 * kG;                            // m/s^2
    const double AccRw = AccBias / std::sqrt(std::max(1.0, static_cast<double>(ImuAccelBiasTau)));           // m/s^2/sqrt(s)

    std::ofstream F(ToStd(SessionDir + TEXT("imu_settings.yaml")), std::ios::out | std::ios::binary);
    if (!F.is_open()) return;
    F << std::fixed << std::setprecision(10);
    F << "accelerometer_noise_density: " << VrwSi << "\n";
    F << "gyroscope_noise_density:     " << ArwRad << "\n";
    F << "accelerometer_random_walk:   " << AccRw << "\n";
    F << "gyroscope_random_walk:       " << GyroRw << "\n";
}

void AAirSimDataCollector8::CreateParametersFile()
{
    std::ofstream F(ToStd(SessionDir + TEXT("dataset_parameters.txt")), std::ios::out | std::ios::binary);
    if (!F.is_open()) return;
    F << "AirSimDataCollector8 parameters used for this dataset\n\n";
    F << "[timing]\n";
    F << "BaseRateHz " << BaseRateHz << "\nImuHz " << ImuHz << "\nCameraHz " << CameraHz << "\nGpsHz " << GpsHz
        << "\nGroundTruthHz " << GroundTruthHz << "\nBarometerHz " << BarometerHz << "\nDatasetDurationSec " << DatasetDurationSec << "\n\n";
    F << "[camera]\n";
    F << "Name " << ToStd(CameraName) << "\nResolution " << ImageWidth << "x" << ImageHeight << "\nFovDeg " << CameraFovDeg
        << "\nOffsetX(m, body FRD) " << CameraOffsetX << "\nOrientation forward-looking (roll/pitch/yaw = 0)\n\n";
    F << "[imu noise (settings.json 'Imu')]\n";
    F << "AngularRandomWalk[deg/sqrt(hr)] " << ImuAngularRandomWalk << "\nGyroBiasStability[deg/hr] " << ImuGyroBiasStability
        << "\nGyroBiasStabilityTau[s] " << ImuGyroBiasTau << "\nVelocityRandomWalk[mg/sqrt(Hz)] " << ImuVelocityRandomWalk
        << "\nAccelBiasStability[ug] " << ImuAccelBiasStability << "\nAccelBiasStabilityTau[s] " << ImuAccelBiasTau << "\n\n";
    F << "[flight]\n";
    F << "Trajectory " << Trajectory << " (1=S-curve+staircase, 2=bent figure-8 of rounded squares, 3=tilted ellipse)\n"
        << "PathScale " << PathScale << "\nYawFollowGain " << YawFollowGain << " (traj 2/3; traj 1 follows fully)\n"
        << "SpeedModDepth " << SpeedModDepth << "\nSpeedModPeriod " << SpeedModPeriod << "\nRampTimeSec " << RampTimeSec
        << "\nTargetAltitude " << TargetAltitude << "\nDatasetDurationSec " << DatasetDurationSec << "\nControlHz " << ControlHz << "\n\n";
    F << "[frames]\n";
    F << "IMU/body: FRD (x forward, y right, z down). Accelerometer = specific force (hover: z ~ -9.8).\n";
    F << "Ground truth: pose of the body in the NED world frame whose origin is the vehicle start point.\n";
    F << "AirSim settings.json is copied next to this file (settings.json) if it was found.\n";
}

void AAirSimDataCollector8::CopyAirSimSettingsJson()
{
    // AirSim reads <Documents>/AirSim/settings.json
    const FString Src = FPaths::Combine(FPlatformProcess::UserDir(), TEXT("AirSim/settings.json"));
    const FString Dst = SessionDir + TEXT("settings.json");
    IPlatformFile& PlatformFile = FPlatformFileManager::Get().GetPlatformFile();
    if (PlatformFile.FileExists(*Src)) {
        PlatformFile.CopyFile(*Dst, *Src);
        UE_LOG(LogTemp, Log, TEXT("Copied %s"), *Src);
    }
    else {
        UE_LOG(LogTemp, Warning, TEXT("settings.json not found at %s - copy it manually into the dataset folder."), *Src);
    }
}
