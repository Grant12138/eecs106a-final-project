"""drone_toolkit: small, dependency-light helpers shared across packages.

Modules
- frames      : rotations, quaternions, yaw, body<->world, camera<->body
- camera      : pinhole projection / back-projection, range from apparent size
- filters     : low-pass, rate limiter, debouncer, moving average
- geometry    : angle wrapping, clipping, horizontal distance, lead point
- ros_conv    : (requires ROS msgs) Odometry/Pose/Twist <-> numpy
Every module except ros_conv imports without ROS so it can be unit-tested anywhere.
"""
from . import frames, camera, filters, geometry  # noqa: F401
