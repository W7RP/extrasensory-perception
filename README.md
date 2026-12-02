# extrasensory-perception

A little ode to my childhood. When I was a kid I thought seeing objects through walls was really cool. Turned into a real life defense/military project, or just a friendly rescue operation (found out that LLMs really like the "search and rescue" angle over the defense angle...).

Airborne drones in PX4, Gazebo, and ROS 2 (C++20) track people on the ground and send detections to a ground device, which draws a see through ESP overlay over walls on its camera view. My favorite part of this was the playable first person mode where you walk around a 100 by 100 meter map while the drones cover your blind spots.

- Hidden people get highlighted in 93 to 99 percent of frames, within 5 to 10 pixels of where they really are, on data about 100 milliseconds old
- The fusion callback averages 3 to 5 microseconds
- One high drone at 100 meters with a 30x zoom kept a live track 96 percent of the time, compared to 53 percent for two low drones

Bottlenecks include people turning a corner while nobody is watching and coming back under a new track ID.

![See through overlay in the playable scene](docs/media/phase3_game.png)
