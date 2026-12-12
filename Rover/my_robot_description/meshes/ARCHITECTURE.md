# Model and sensors / meshes

Mesh assets provide visual geometry. Check scaling and local origins against the model definition.

The active launch builds MarsRover1 in memory with a 0.128 m wheel radius and 0.71044 m track. The generic RGB-D camera supplies 640 x 480 images, calibration and a depth cloud. The bridge exposes /imu/data and /odom to the estimator.

## Contents

[Camera.STL](Camera.STL) · [IMU.STL](IMU.STL) · [Steering1.STL](Steering1.STL) · [Steering2.STL](Steering2.STL) · [Steering3.STL](Steering3.STL) · [Steering4.STL](Steering4.STL) · [Tire1.STL](Tire1.STL) · [Tire2.STL](Tire2.STL) · [Tire3.STL](Tire3.STL) · [Tire4.STL](Tire4.STL) · [sim](sim)

## Integration limits

The IMU inertia and collisions are approximations. Mesh file URIs require RViz to see the same installed paths. Joint feedback is not physical encoder data.

## Review step

Compare camera and wheel frames against base_link. Check base_footprint at -0.4282915 m and leave bridge_sim_tf off with EKF.

[System architecture](../../../ARCHITECTURE.md)
