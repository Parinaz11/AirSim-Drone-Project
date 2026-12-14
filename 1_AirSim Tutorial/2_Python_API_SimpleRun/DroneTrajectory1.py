
import airsim
import time

# 1. Connect to the AirSim simulator
client = airsim.MultirotorClient()
client.confirmConnection()

# 2. Enable the drone's motors and take control
client.enableApiControl(True)
client.armDisarm(True)

# 3. Take off
client.takeoffAsync().join()

# 4. Fly up to 10 meters
# In AirSim, negative Z means upward
client.moveToZAsync(-10, 2).join()

# 5. Fly forward 5 meters
# Positive X means forward in the default starting orientation
client.moveToPositionAsync(5, 0, -10, 2).join()

# 6. Turn right by 90 degrees
client.rotateToYawAsync(90).join()

# 7. Fly 5 meters to the right
client.moveToPositionAsync(5, 5, -10, 2).join()

# 8. Hover in place
client.hoverAsync().join()

# 9. Land
client.landAsync().join()

# 10. Release control
client.armDisarm(False)
client.enableApiControl(False)
