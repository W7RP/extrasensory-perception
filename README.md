# extrasensory-perception

I really wanted IRL "wallhacks", so here we are.

This is a simulation of "cooperative perception" where drones in the sky (where else would a drone be?) track ground targets and send detections to a ground device of choice (in my case it's just a simulated camera). The result grants the ground device the ability to "see through walls".

The whole project could be done with any number of devices. The core concept is just sensor fusion.

Built in C++20 with PX4 SITL, Gazebo Harmonic, and ROS 2. Includes a playable mode where you can walk around a small generated map while the drones cover your blind spots.

![See-through overlay in the playable scene](docs/media/phase3_game.png)
