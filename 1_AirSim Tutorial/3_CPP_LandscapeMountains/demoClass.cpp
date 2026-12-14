
#include "demoClass.h"

#include "Async/Async.h"
#include "vehicles/multirotor/api/MultirotorRpcLibClient.hpp"

AdemoClass::AdemoClass()
{
    PrimaryActorTick.bCanEverTick = false;
}

void AdemoClass::BeginPlay()
{
    Super::BeginPlay();

    // Run drone commands in a separate thread
    Async(EAsyncExecution::Thread, []()
        {
            // 1. Connect to AirSim
            msr::airlib::MultirotorRpcLibClient client;
            client.confirmConnection();

            // 2. Enable drone control
            client.enableApiControl(true);
            client.armDisarm(true);

            // 3. Take off
            client.takeoffAsync()->waitOnLastTask();

            // 4. Fly up to 10 meters
            client.moveToZAsync(-10, 2)->waitOnLastTask();

            // 5. Fly forward 5 meters
            client.moveToPositionAsync(5, 0, -10, 2)->waitOnLastTask();

            // 6. Turn right 90 degrees
            client.rotateToYawAsync(90)->waitOnLastTask();

            // 7. Move 5 meters to the right
            client.moveToPositionAsync(5, 5, -10, 2)->waitOnLastTask();

            // 8. Hover
            client.hoverAsync()->waitOnLastTask();

            // 9. Land
            client.landAsync()->waitOnLastTask();

            // 10. Release control
            client.armDisarm(false);
            client.enableApiControl(false);
        });
}
